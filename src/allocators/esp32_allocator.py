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
    """Build the live JSON STATE sync payload for all elevators."""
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


class ESP32WiFiAllocator(Allocator):
    """Proxy Allocator offloading allocation to an ESP32 (or Mock ESP32) over TCP JSON."""

    name: str = "ESP32-WiFi"

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 8765,
        timeout_ms: int = 1500,
        allow_fallback: bool = True,
    ) -> None:
        self.host = host
        self.port = port
        self.timeout_sec = max(0.05, timeout_ms / 1000.0)
        self.allow_fallback = allow_fallback
        self.fallback = SmartDestinationDispatchAllocator()

        self._sock: Optional[socket.socket] = None
        self._rfile: Any = None
        self._last_planned_routes: dict[int, list[int]] = {}
        self.remote_calls_succeeded: int = 0
        self.fallback_calls: int = 0
        self.compute_us_history: list[int] = []
        self.roundtrip_ms_history: list[float] = []

    def _connect(self) -> None:
        self._disconnect()
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout_sec)
        sock.settimeout(self.timeout_sec)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock = sock
        self._rfile = sock.makefile("r", encoding="utf-8", newline="\n")

    def _disconnect(self) -> None:
        if self._rfile is not None:
            try:
                self._rfile.close()
            except Exception:
                pass
            self._rfile = None
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None

    def _send_json(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self._sock is None or self._rfile is None:
            self._connect()
        assert self._sock is not None and self._rfile is not None
        wire = (json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8")
        self._sock.sendall(wire)
        line = self._rfile.readline()
        if not line:
            raise ConnectionError("ESP32 TCP connection closed unexpectedly")
        return json.loads(line)

    def initialize(self, building: Building) -> None:
        self.fallback.initialize(building)
        self._last_planned_routes.clear()
        try:
            self._connect()
            resp = self._send_json(build_init_payload(building))
            if resp.get("status") != "OK":
                raise RuntimeError(f"ESP32 INIT rejected: {resp}")
        except Exception as exc:
            self._disconnect()
            if not self.allow_fallback:
                raise ConnectionError(
                    f"Failed to initialize ESP32 WiFi allocator at {self.host}:{self.port}: {exc}"
                ) from exc
            logger.warning("ESP32 WiFi unreachable at %s:%d (%s); using local fallback.", self.host, self.port, exc)

    def get_planned_route(self, elevator_id: int) -> Optional[list[int]]:
        return self._last_planned_routes.get(elevator_id)

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        try:
            t0 = time.perf_counter()
            state_resp = self._send_json(build_state_payload(building, current_time))
            if state_resp.get("status") != "OK":
                raise RuntimeError(f"ESP32 STATE failed: {state_resp}")

            alloc_req = {
                "cmd": "ALLOCATE",
                "time": round(current_time, 3),
                "src": call.src,
                "target": call.target,
                "weight_kg": round(call.weight_kg, 1),
            }
            resp = self._send_json(alloc_req)
            rtt_ms = (time.perf_counter() - t0) * 1000.0

            if resp.get("status") != "OK" or "elevator_id" not in resp:
                raise RuntimeError(f"ESP32 ALLOCATE failed: {resp}")

            elevator_id = int(resp["elevator_id"])
            # Validate returned elevator can serve this call
            if not building.get_elevator(elevator_id).can_serve(call.src, call.target):
                raise ValueError(f"ESP32 returned ineligible elevator {elevator_id}")

            if isinstance(resp.get("route"), list):
                self._last_planned_routes[elevator_id] = [int(f) for f in resp["route"]]
            self.remote_calls_succeeded += 1
            self.roundtrip_ms_history.append(rtt_ms)
            if "compute_us" in resp:
                self.compute_us_history.append(int(resp["compute_us"]))
            return elevator_id

        except Exception as exc:
            self._disconnect()
            if not self.allow_fallback:
                raise
            self.fallback_calls += 1
            logger.warning("ESP32 WiFi allocation failed (%s); falling back locally.", exc)
            eid = self.fallback.allocate(call, building, current_time)
            route = self.fallback.get_planned_route(eid)
            if route is not None:
                self._last_planned_routes[eid] = route
            return eid

    def on_step(self, building: Building, current_time: float) -> None:
        self.fallback.on_step(building, current_time)

    def close(self) -> None:
        self._disconnect()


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
            logger.warning("ESP32 BLE allocation failed (%s); falling back locally.", exc)
            eid = self.fallback.allocate(call, building, current_time)
            route = self.fallback.get_planned_route(eid)
            if route is not None:
                self._last_planned_routes[eid] = route
            return eid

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
