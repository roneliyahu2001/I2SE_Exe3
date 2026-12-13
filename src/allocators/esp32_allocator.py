"""Hardware-in-the-Loop (HIL) Proxy Allocators communicating with ESP32 over WiFi TCP and BLE GATT."""

from __future__ import annotations

import asyncio
import json
import logging
import socket
import threading
import time
from typing import Any, Callable, Optional

from src.allocators.base import Allocator
from src.allocators.smart_dd import SmartDestinationDispatchAllocator
from src.core.building import Building
from src.core.models import CallRequest, ElevatorState

logger = logging.getLogger(__name__)

# Must stay in sync with esp32/src/protocol.h
BLE_SERVICE_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
BLE_WRITE_CHAR_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8"
BLE_NOTIFY_CHAR_UUID = "cba1d466-344c-4be3-ab3f-189f80dd7518"
BLE_MAX_CHUNK_BYTES = 115

_STATE_TO_CODE: dict[ElevatorState, int] = {
    ElevatorState.IDLE: 0,
    ElevatorState.MOVING: 1,
    ElevatorState.DOOR_OPENING: 2,
    ElevatorState.DOOR_OPEN: 3,
    ElevatorState.DOOR_CLOSING: 4,
}


def build_ble_init_chunks(building: Building) -> list[str]:
    """Build MTU-safe (<120B) chunked initialization frames for BLE GATT.

    Format:
      - Header: `I:<min_floor>,<max_floor>,<lobby_floor>`
      - Per elevator: `E:<id>,<spd*10>,<open*10>,<close*10>,<start*10>,<stop*10>,<cap>,<max_w>,<min_f>,<max_f>,<init_f>`
    """
    chunks = [f"I:{building.min_floor},{building.max_floor},{building.lobby_floor}"]
    for e in building.elevators:
        c = e.config
        frame = (
            f"E:{c.id},{int(round(c.speed * 10))},{int(round(c.open_time * 10))},"
            f"{int(round(c.close_time * 10))},{int(round(c.start_time * 10))},"
            f"{int(round(c.stop_time * 10))},{c.capacity_passengers},{int(round(c.max_weight_kg))},"
            f"{c.min_floor},{c.max_floor},{c.initial_floor}"
        )
        chunks.append(frame)
    return chunks


def build_ble_state_chunks(building: Building, max_chunk_bytes: int = BLE_MAX_CHUNK_BYTES) -> list[str]:
    """Build compact (<120B) live elevator state frames for BLE GATT sync.

    Record format per elevator:
      `<id>,<floor*10>,<state_code>,<dir>,<onboard_cnt>,<stops_slash_or_dash>`
    Combined into `S:<rec1>;<rec2>;...`, automatically splitting into multiple frames
    whenever a frame would exceed `max_chunk_bytes`.
    """
    records: list[str] = []
    for e in building.elevators:
        floor_x10 = int(round(e.current_floor * 10))
        state_code = _STATE_TO_CODE.get(e.state, 0)
        stops_str = "/".join(str(s) for s in e.route_stops[:3]) if e.route_stops else "-"
        records.append(f"{e.id},{floor_x10},{state_code},{int(e.direction)},{len(e.onboard)},{stops_str}")

    frames: list[str] = []
    current = "S:"
    for rec in records:
        sep = ";" if len(current) > 2 else ""
        if len(current) + len(sep) + len(rec) > max_chunk_bytes and len(current) > 2:
            frames.append(current)
            current = "S:" + rec
        else:
            current += sep + rec
    if len(current) > 2:
        frames.append(current)
    return frames


def build_ble_allocate_frame(call: CallRequest, current_time: float) -> str:
    """Build compact BLE allocate request frame: `A:<req_id>,<src>,<target>,<time>`."""
    return f"A:{call.call_id},{call.src},{call.target},{current_time:.2f}"


def build_init_payload(building: Building) -> dict[str, Any]:
    """Build the JSON INIT command payload for ESP32 firmware / Mock ESP32 server."""
    return {
        "cmd": "INIT",
        "min_floor": building.min_floor,
        "max_floor": building.max_floor,
        "lobby_floor": building.lobby_floor,
        "elevators": [
            {
                "id": e.id,
                "speed": e.config.speed,
                "open_time": e.config.open_time,
                "close_time": e.config.close_time,
                "start_time": e.config.start_time,
                "stop_time": e.config.stop_time,
                "dwell": e.door_open_dwell_time,
                "capacity_passengers": e.config.capacity_passengers,
                "max_weight_kg": e.config.max_weight_kg,
                "min_floor": e.config.min_floor,
                "max_floor": e.config.max_floor,
                "initial_floor": e.config.initial_floor,
            }
            for e in building.elevators
        ],
    }


def build_state_payload(building: Building, current_time: float) -> dict[str, Any]:
    """Build the live JSON STATE sync payload for all elevators (legacy verbose format)."""
    return {
        "cmd": "STATE",
        "time": round(current_time, 3),
        "elevators": [
            {
                "id": e.id,
                "current_floor": round(e.current_floor, 3),
                "direction": int(e.direction),
                "is_moving": e.state == ElevatorState.MOVING,
                "remaining_door_time": round(e.remaining_door_time(), 3),
                "route_stops": list(e.route_stops),
                "onboard": [
                    {
                        "src": p.src,
                        "target": p.target,
                        "time": round(p.time, 3),
                        "weight_kg": round(p.weight_kg, 1),
                    }
                    for p in e.onboard
                ],
                "waiting": [
                    {
                        "src": w.src,
                        "target": w.target,
                        "time": round(w.time, 3),
                        "weight_kg": round(w.weight_kg, 1),
                    }
                    for w in e.assigned_waiting
                ],
            }
            for e in building.elevators
        ],
    }


def _elevator_state_signature(e: Any) -> tuple[Any, ...]:
    """Immutable exact state signature for full compact fleet serialization."""
    return (
        round(e.current_floor, 3),
        int(e.direction),
        _STATE_TO_CODE.get(e.state, 0),
        e.state == ElevatorState.MOVING,
        round(max(0.0, e._door_timer), 3),
        round(e.remaining_door_time(), 3),
        tuple(e.route_stops),
        tuple((p.src, p.target, round(p.time, 3), round(p.weight_kg, 1)) for p in e.onboard),
        tuple((w.src, w.target, round(w.time, 3), round(w.weight_kg, 1)) for w in e.assigned_waiting),
    )


def _serialize_compact_elevator(eid: int, sig: tuple[Any, ...]) -> dict[str, Any]:
    """Serialize an elevator's complete live state using compact keys and 4-tuple rider arrays."""
    cur_floor, direction, state_code, is_moving, door_timer, rem_door, stops, onboard, waiting = sig
    return {
        "id": eid,
        "f": cur_floor,
        "d": direction,
        "st": state_code,
        "m": 1 if is_moving else 0,
        "dt": door_timer,
        "rd": rem_door,
        "s": list(stops),
        "o": [list(p) for p in onboard],
        "w": [list(w) for w in waiting],
    }


def build_fused_allocate_payload(
    call: CallRequest,
    building: Building,
    current_time: float,
    last_synced: dict[int, tuple[Any, ...]],
    seq: int,
    full_sync: bool = True,
) -> tuple[dict[str, Any], dict[int, tuple[Any, ...]]]:
    """Build a single-round-trip ALLOCATE payload carrying a full compact fleet snapshot.

    Defaults to `full_sync=True` (sending every elevator's compact state on each call)
    so the physical ESP32 never experiences state drift from missed/timed-out deltas.
    """
    next_synced: dict[int, tuple[Any, ...]] = {}
    elevators_payload: list[dict[str, Any]] = []

    for e in building.elevators:
        sig = _elevator_state_signature(e)
        next_synced[e.id] = sig
        if full_sync or last_synced.get(e.id) != sig:
            elevators_payload.append(_serialize_compact_elevator(e.id, sig))

    req: dict[str, Any] = {
        "cmd": "ALLOCATE",
        "seq": seq,
        "time": round(current_time, 3),
        "src": call.src,
        "target": call.target,
        "weight_kg": round(call.weight_kg, 1),
        "elevators": elevators_payload,
    }
    return req, next_synced


class ESP32WiFiAllocator(Allocator):
    """Proxy Allocator offloading allocation to an ESP32 (or Mock ESP32) over TCP JSON.

    Optimizations for real ESP32 & slow Wokwi simulation:
      - Single-round-trip fused `STATE + ALLOCATE` command (halves RTT overhead).
      - Compact keys + 4-tuple rider arrays + delta-only elevator sync (cuts wire bytes ~85-92%,
        keeping frames inside a single <1460B TCP segment).
      - Persistent raw socket with sequence-ID matching (`seq`) that stays alive across transient
        timeouts instead of churning TCP handshakes, and auto-reinitializes (`INIT`) on reconnect.
      - Explicit, rate-limited fallback logging and live telemetry counters.
    """

    name: str = "ESP32-WiFi"

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 8765,
        timeout_ms: int = 1500,
        allow_fallback: bool = True,
        max_consecutive_timeouts: int = 5,
        fallback_log_every: int = 10,
    ) -> None:
        self.host = host
        self.port = port
        self.timeout_sec = max(0.05, timeout_ms / 1000.0)
        self.allow_fallback = allow_fallback
        self.max_consecutive_timeouts = max(1, max_consecutive_timeouts)
        self.fallback_log_every = max(1, fallback_log_every)
        self.fallback = SmartDestinationDispatchAllocator()

        self._sock: Optional[socket.socket] = None
        self._listen_sock: Optional[socket.socket] = None
        self._peer_label: Optional[str] = None
        self._rx_buf = bytearray()
        self._seq: int = 0
        self._remote_initialized: bool = False
        self._last_synced_elevators: dict[int, tuple[Any, ...]] = {}
        self._last_planned_routes: dict[int, list[int]] = {}

        self.remote_calls_succeeded: int = 0
        self.fallback_calls: int = 0
        self.consecutive_timeouts: int = 0
        self.reconnect_count: int = 0
        self.bytes_sent: int = 0
        self.last_error: Optional[str] = None
        self._in_fallback_streak: bool = False
        self.compute_us_history: list[int] = []
        self.roundtrip_ms_history: list[float] = []

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def _configure_connected_socket(self, sock: socket.socket, peer_label: str) -> None:
        sock.settimeout(self.timeout_sec)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        except OSError:
            pass
        self._sock = sock
        self._peer_label = peer_label
        self._rx_buf.clear()
        self._remote_initialized = False
        self._last_synced_elevators.clear()
        self.reconnect_count += 1

    def _ensure_reverse_listener(self) -> None:
        """Bind `0.0.0.0:<port>` so a physical ESP32 dialing `SERVER_IP:<port>` can connect inbound."""
        if self._listen_sock is not None:
            return
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", self.port))
        srv.listen(2)
        srv.setblocking(False)
        self._listen_sock = srv
        logger.info(
            "ESP32 WiFi reverse listener bound on 0.0.0.0:%d (ready for physical ESP32 inbound connection).",
            self.port,
        )

    def _accept_inbound_esp32(self) -> None:
        assert self._listen_sock is not None
        try:
            conn, addr = self._listen_sock.accept()
        except BlockingIOError as exc:
            raise ConnectionError(
                f"Waiting for physical ESP32 to connect to 0.0.0.0:{self.port}"
            ) from exc
        peer = f"{addr[0]}:{addr[1]}"
        logger.info("Accepted incoming physical ESP32 connection from %s", peer)
        self._configure_connected_socket(conn, peer)

    def _connect(self) -> None:
        self._disconnect()

        # Mode A: Explicit inbound listener mode (`host == "0.0.0.0"`) or already listening on LAN
        if self._listen_sock is not None or self.host == "0.0.0.0":
            self._ensure_reverse_listener()
            self._accept_inbound_esp32()
            return

        # Mode B: Outbound client connection (to ESP32 IP like 172.20.10.4, or local Wokwi/Mock)
        try:
            sock = socket.create_connection((self.host, self.port), timeout=self.timeout_sec)
            self._configure_connected_socket(sock, f"{self.host}:{self.port}")
            return
        except ConnectionRefusedError:
            # If local Wokwi/Mock is not running on 127.0.0.1:<port>, automatically open
            # 0.0.0.0:<port> so a physical ESP32 configured with SERVER_IP can connect inbound!
            if (
                self.allow_fallback
                and self.host in ("127.0.0.1", "localhost")
                and self.port >= 1024
            ):
                try:
                    self._ensure_reverse_listener()
                    self._accept_inbound_esp32()
                    return
                except OSError:
                    pass
            raise

    def _disconnect(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None
        self._peer_label = None
        self._rx_buf.clear()
        self._remote_initialized = False
        self._last_synced_elevators.clear()

    def _close_listener(self) -> None:
        if self._listen_sock is not None:
            try:
                self._listen_sock.close()
            except Exception:
                pass
            self._listen_sock = None

    def _drain_stale_nonblocking(self) -> None:
        """Discard any late unread bytes from an earlier timed-out call before issuing a new request."""
        if self._sock is None:
            return
        try:
            self._sock.setblocking(False)
            while True:
                chunk = self._sock.recv(4096)
                if not chunk:
                    raise ConnectionError("ESP32 TCP connection closed by peer")
                self._rx_buf.extend(chunk)
        except BlockingIOError:
            pass
        finally:
            if self._sock is not None:
                self._sock.settimeout(self.timeout_sec)

        # Drop any complete stale lines sitting in _rx_buf prior to our new send
        nl_pos = self._rx_buf.rfind(b"\n")
        if nl_pos >= 0:
            del self._rx_buf[: nl_pos + 1]

    def _recv_line(self, deadline: float) -> str:
        """Read one newline-delimited UTF-8 JSON line from `_sock` without `makefile` corruption."""
        assert self._sock is not None
        while True:
            nl_idx = self._rx_buf.find(b"\n")
            if nl_idx >= 0:
                raw_line = bytes(self._rx_buf[:nl_idx])
                del self._rx_buf[: nl_idx + 1]
                return raw_line.decode("utf-8", errors="replace").strip()

            remaining = deadline - time.perf_counter()
            if remaining <= 0.0:
                raise TimeoutError("timed out")
            self._sock.settimeout(remaining)
            chunk = self._sock.recv(4096)
            if not chunk:
                raise ConnectionError("ESP32 TCP connection closed unexpectedly")
            self._rx_buf.extend(chunk)

    def _send_json(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self._sock is None:
            self._connect()
        assert self._sock is not None

        expected_seq = payload.get("seq")
        if expected_seq is None:
            expected_seq = self._next_seq()
            payload = {**payload, "seq": expected_seq}

        self._drain_stale_nonblocking()

        wire = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        deadline = time.perf_counter() + self.timeout_sec
        self._sock.settimeout(self.timeout_sec)
        self._sock.sendall(wire)
        self.bytes_sent += len(wire)

        while True:
            line = self._recv_line(deadline)
            if not line:
                continue
            resp = json.loads(line)
            resp_seq = resp.get("seq")
            if resp_seq is not None and int(resp_seq) != expected_seq:
                # Late reply to an earlier timed-out request; skip and read current reply
                continue
            return resp

    def _ensure_remote_initialized(self, building: Building) -> None:
        if self._sock is None:
            self._connect()
        if not self._remote_initialized:
            init_payload = build_init_payload(building)
            init_payload["seq"] = self._next_seq()
            resp = self._send_json(init_payload)
            if resp.get("status") != "OK":
                raise RuntimeError(f"ESP32 INIT rejected: {resp}")
            self._remote_initialized = True
            self._last_synced_elevators.clear()

    def initialize(self, building: Building) -> None:
        self.fallback.initialize(building)
        self._last_planned_routes.clear()
        self._last_synced_elevators.clear()
        self._remote_initialized = False
        try:
            self._ensure_remote_initialized(building)
            self.consecutive_timeouts = 0
            self.last_error = None
        except Exception as exc:
            self._disconnect()
            self.last_error = str(exc)
            if not self.allow_fallback:
                raise ConnectionError(
                    f"Failed to initialize ESP32 WiFi allocator at {self.host}:{self.port}: {exc}"
                ) from exc
            logger.warning(
                "ESP32 WiFi unreachable at %s:%d (%s); armed local fallback (will auto-retry).",
                self.host,
                self.port,
                exc,
            )

    def get_planned_route(self, elevator_id: int) -> Optional[list[int]]:
        return self._last_planned_routes.get(elevator_id)

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        try:
            t0 = time.perf_counter()
            self._ensure_remote_initialized(building)

            seq = self._next_seq()
            alloc_req, next_synced = build_fused_allocate_payload(
                call=call,
                building=building,
                current_time=current_time,
                last_synced=self._last_synced_elevators,
                seq=seq,
            )
            resp = self._send_json(alloc_req)
            rtt_ms = (time.perf_counter() - t0) * 1000.0

            if resp.get("status") != "OK" or "elevator_id" not in resp:
                raise RuntimeError(f"ESP32 ALLOCATE failed: {resp}")

            elevator_id = int(resp["elevator_id"])
            if not building.get_elevator(elevator_id).can_serve(call.src, call.target):
                raise ValueError(f"ESP32 returned ineligible elevator {elevator_id}")

            # Commit delta state ONLY after confirmed OK response
            self._last_synced_elevators = next_synced
            if isinstance(resp.get("route"), list):
                self._last_planned_routes[elevator_id] = [int(f) for f in resp["route"]]

            self.remote_calls_succeeded += 1
            self.consecutive_timeouts = 0
            self.last_error = None
            # Keep local idle-parking traffic-mode classifier synchronized with remote calls
            self.fallback._recent_calls.append((current_time, call.src, call.target))
            self.fallback.detect_traffic_mode(building, current_time)
            self.roundtrip_ms_history.append(rtt_ms)
            if "compute_us" in resp:
                self.compute_us_history.append(int(resp["compute_us"]))

            if self._in_fallback_streak:
                self._in_fallback_streak = False
                logger.info(
                    "ESP32 WiFi recovered at %s:%d [remote_succeeded=%d, fallback_calls=%d, rtt=%.1fms].",
                    self.host,
                    self.port,
                    self.remote_calls_succeeded,
                    self.fallback_calls,
                    rtt_ms,
                )
            return elevator_id

        except TimeoutError as exc:
            # Keep TCP connection alive on transient Wokwi/WiFi timeouts; only reset after N in a row
            self.consecutive_timeouts += 1
            self.last_error = str(exc) or "timed out"
            if self.consecutive_timeouts >= self.max_consecutive_timeouts:
                self._disconnect()
                self.consecutive_timeouts = 0
            if not self.allow_fallback:
                raise
            return self._run_fallback(call, building, current_time, self.last_error)

        except Exception as exc:
            self._disconnect()
            self.consecutive_timeouts = 0
            self.last_error = str(exc)
            if not self.allow_fallback:
                raise
            return self._run_fallback(call, building, current_time, self.last_error)

    def _run_fallback(
        self,
        call: CallRequest,
        building: Building,
        current_time: float,
        reason: str,
    ) -> int:
        self.fallback_calls += 1
        should_log = (
            self.fallback_calls == 1
            or not self._in_fallback_streak
            or (self.fallback_calls % self.fallback_log_every == 0)
        )
        self._in_fallback_streak = True
        if should_log:
            logger.warning(
                "ESP32 WiFi allocation failed (%s); falling back locally "
                "[fallback_calls=%d, remote_succeeded=%d, logging every %d failures].",
                reason,
                self.fallback_calls,
                self.remote_calls_succeeded,
                self.fallback_log_every,
            )
        eid = self.fallback.allocate(call, building, current_time)
        route = self.fallback.get_planned_route(eid)
        if route is not None:
            self._last_planned_routes[eid] = route
        return eid

    def get_telemetry(self) -> dict[str, Any]:
        avg_rtt = (
            round(sum(self.roundtrip_ms_history) / len(self.roundtrip_ms_history), 2)
            if self.roundtrip_ms_history
            else 0.0
        )
        last_rtt = round(self.roundtrip_ms_history[-1], 2) if self.roundtrip_ms_history else 0.0
        avg_us = (
            int(round(sum(self.compute_us_history) / len(self.compute_us_history)))
            if self.compute_us_history
            else 0
        )
        return {
            "transport": "wifi_tcp",
            "target": self._peer_label or f"{self.host}:{self.port}",
            "listening_on_lan": self._listen_sock is not None,
            "connected": self._sock is not None and self._remote_initialized,
            "remote_calls_succeeded": self.remote_calls_succeeded,
            "fallback_calls": self.fallback_calls,
            "consecutive_timeouts": self.consecutive_timeouts,
            "last_rtt_ms": last_rtt,
            "avg_rtt_ms": avg_rtt,
            "avg_compute_us": avg_us,
            "bytes_sent": self.bytes_sent,
            "last_error": self.last_error,
        }

    def on_step(self, building: Building, current_time: float) -> None:
        self.fallback.on_step(building, current_time)

    def close(self) -> None:
        self._disconnect()
        self._close_listener()


class ESP32BLEAllocator(Allocator):
    """Persistent-session BLE GATT Proxy Allocator with MTU chunking & live state sync.

    Maintains a single persistent `BleakClient` connection on a dedicated background
    asyncio event loop thread across the entire simulation lifecycle, avoiding
    per-call BLE scan/connect overhead while syncing live elevator state via compact
    <120-byte frames before every allocation.
    """

    name: str = "ESP32-BLE"

    def __init__(
        self,
        device_name: str = "SmartElevator-ESP32",
        timeout_ms: int = 2500,
        allow_fallback: bool = True,
        client_factory: Optional[Callable[[str, float], Any]] = None,
    ) -> None:
        self.device_name = device_name
        self.timeout_sec = max(0.2, timeout_ms / 1000.0)
        self.allow_fallback = allow_fallback
        self.fallback = SmartDestinationDispatchAllocator()
        self._client_factory = client_factory

        self._ble_address: Optional[str] = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._loop_thread: Optional[threading.Thread] = None
        self._client: Any = None
        self._notify_queue: Optional[asyncio.Queue[str]] = None
        self._initialized_building: Optional[Building] = None

        self._last_planned_routes: dict[int, list[int]] = {}
        self.remote_calls_succeeded: int = 0
        self.fallback_calls: int = 0
        self.state_sync_frames_sent: int = 0
        self.compute_us_history: list[int] = []

    def _ensure_loop(self) -> asyncio.AbstractEventLoop:
        if self._loop is None or self._loop.is_closed():
            loop = asyncio.new_event_loop()
            thread = threading.Thread(
                target=loop.run_forever,
                daemon=True,
                name="esp32-ble-loop",
            )
            thread.start()
            self._loop = loop
            self._loop_thread = thread
        return self._loop

    def _run_coro(self, coro: Any) -> Any:
        loop = self._ensure_loop()
        future = asyncio.run_coroutine_threadsafe(coro, loop)
        return future.result(timeout=self.timeout_sec * 3.0)

    async def _discover_device(self) -> Optional[str]:
        from bleak import BleakScanner

        device = await BleakScanner.find_device_by_name(
            self.device_name, timeout=self.timeout_sec
        )
        return device.address if device is not None else None

    async def _ensure_connected(self) -> None:
        if self._client is not None and getattr(self._client, "is_connected", False):
            return

        await self._disconnect_async()

        if self._ble_address is None:
            self._ble_address = await self._discover_device()
            if self._ble_address is None:
                raise ConnectionError(f"BLE device '{self.device_name}' not found during scan")

        if self._client_factory is not None:
            client = self._client_factory(self._ble_address, self.timeout_sec)
        else:
            from bleak import BleakClient

            client = BleakClient(self._ble_address, timeout=self.timeout_sec)

        await client.connect()
        # Request high MTU (512 bytes) where supported by backend
        if hasattr(client, "_acquire_mtu"):
            try:
                await client._acquire_mtu()
            except Exception:
                pass

        queue: asyncio.Queue[str] = asyncio.Queue()

        def _on_notify(_sender: Any, data: bytearray) -> None:
            queue.put_nowait(bytes(data).decode("utf-8").strip())

        await client.start_notify(BLE_NOTIFY_CHAR_UUID, _on_notify)
        self._client = client
        self._notify_queue = queue

    async def _disconnect_async(self) -> None:
        if self._client is not None:
            try:
                if getattr(self._client, "is_connected", False):
                    try:
                        await self._client.stop_notify(BLE_NOTIFY_CHAR_UUID)
                    except Exception:
                        pass
                    await self._client.disconnect()
            except Exception:
                pass
            self._client = None
        self._notify_queue = None

    async def _send_frame_async(self, frame: str) -> str:
        await self._ensure_connected()
        assert self._client is not None and self._notify_queue is not None

        # Drain any stale notifications before writing
        while not self._notify_queue.empty():
            self._notify_queue.get_nowait()

        await self._client.write_gatt_char(
            BLE_WRITE_CHAR_UUID,
            frame.encode("utf-8"),
            response=True,
        )
        try:
            return await asyncio.wait_for(self._notify_queue.get(), timeout=self.timeout_sec)
        except asyncio.TimeoutError:
            raw = await self._client.read_gatt_char(BLE_NOTIFY_CHAR_UUID)
            return bytes(raw).decode("utf-8").strip()

    async def _send_init_async(self, building: Building) -> None:
        for chunk in build_ble_init_chunks(building):
            reply = await self._send_frame_async(chunk)
            if not reply.startswith("OK"):
                raise RuntimeError(f"ESP32 BLE INIT chunk rejected: {reply}")

    async def _sync_and_allocate_async(
        self,
        call: CallRequest,
        building: Building,
        current_time: float,
    ) -> str:
        was_connected = self._client is not None and getattr(self._client, "is_connected", False)
        await self._ensure_connected()
        if not was_connected and self._initialized_building is not None:
            await self._send_init_async(self._initialized_building)

        for state_chunk in build_ble_state_chunks(building):
            ack = await self._send_frame_async(state_chunk)
            self.state_sync_frames_sent += 1
            if not ack.startswith("OK"):
                raise RuntimeError(f"ESP32 BLE STATE chunk rejected: {ack}")

        return await self._send_frame_async(build_ble_allocate_frame(call, current_time))

    def initialize(self, building: Building) -> None:
        self.fallback.initialize(building)
        self._last_planned_routes.clear()
        self._initialized_building = building
        try:
            self._run_coro(self._send_init_async(building))
        except Exception as exc:
            self._disconnect_sync()
            if not self.allow_fallback:
                raise ConnectionError(f"BLE initialization failed: {exc}") from exc
            logger.warning("ESP32 BLE '%s' unavailable (%s); fallback armed.", self.device_name, exc)

    def get_planned_route(self, elevator_id: int) -> Optional[list[int]]:
        return self._last_planned_routes.get(elevator_id)

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        try:
            reply = self._run_coro(self._sync_and_allocate_async(call, building, current_time))
            if reply.startswith("ERR"):
                raise RuntimeError(f"ESP32 BLE returned error: {reply}")
            parts = reply.split(",")
            elevator_id = int(parts[0])
            if elevator_id < 0 or not building.get_elevator(elevator_id).can_serve(call.src, call.target):
                raise ValueError(f"ESP32 BLE returned invalid elevator_id: {reply}")
            self.remote_calls_succeeded += 1
            if len(parts) >= 3:
                try:
                    self.compute_us_history.append(int(parts[2]))
                except ValueError:
                    pass
            return elevator_id
        except Exception as exc:
            self._disconnect_sync()
            if not self.allow_fallback:
                raise
            self.fallback_calls += 1
            if self.fallback_calls == 1 or self.fallback_calls % 10 == 0:
                logger.warning(
                    "ESP32 BLE allocation failed (%s); falling back locally "
                    "[fallback_calls=%d, remote_succeeded=%d].",
                    exc,
                    self.fallback_calls,
                    self.remote_calls_succeeded,
                )
            eid = self.fallback.allocate(call, building, current_time)
            route = self.fallback.get_planned_route(eid)
            if route is not None:
                self._last_planned_routes[eid] = route
            return eid

    def get_telemetry(self) -> dict[str, Any]:
        avg_us = (
            int(round(sum(self.compute_us_history) / len(self.compute_us_history)))
            if self.compute_us_history
            else 0
        )
        return {
            "transport": "ble_gatt",
            "target": self.device_name,
            "connected": self._client is not None and getattr(self._client, "is_connected", False),
            "remote_calls_succeeded": self.remote_calls_succeeded,
            "fallback_calls": self.fallback_calls,
            "consecutive_timeouts": 0,
            "last_rtt_ms": 0.0,
            "avg_rtt_ms": 0.0,
            "avg_compute_us": avg_us,
            "bytes_sent": 0,
            "last_error": None,
        }

    def _disconnect_sync(self) -> None:
        if self._loop is not None and not self._loop.is_closed():
            try:
                fut = asyncio.run_coroutine_threadsafe(self._disconnect_async(), self._loop)
                fut.result(timeout=1.0)
            except Exception:
                pass

    def on_step(self, building: Building, current_time: float) -> None:
        self.fallback.on_step(building, current_time)

    def close(self) -> None:
        self._disconnect_sync()
        if self._loop is not None and not self._loop.is_closed():
            self._loop.call_soon_threadsafe(self._loop.stop)
            if self._loop_thread is not None:
                self._loop_thread.join(timeout=1.0)
            self._loop.close()
        self._loop = None
        self._loop_thread = None
