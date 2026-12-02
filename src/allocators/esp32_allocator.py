"""Hardware-in-the-Loop (HIL) Proxy Allocators communicating with ESP32 over WiFi TCP and BLE GATT."""

from __future__ import annotations

import asyncio
import json
import logging
import socket
import time
from typing import Any, Optional

from src.allocators.base import Allocator
from src.allocators.smart_dd import SmartDestinationDispatchAllocator
from src.core.building import Building
from src.core.models import CallRequest, ElevatorState

logger = logging.getLogger(__name__)

# Must stay in sync with esp32/src/protocol.h
BLE_SERVICE_UUID = "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
BLE_WRITE_CHAR_UUID = "beb5483e-36e1-4688-b7f5-ea07361b26a8"
BLE_NOTIFY_CHAR_UUID = "cba1d466-344c-4be3-ab3f-189f80dd7518"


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
    """Proxy Allocator offloading allocation to an ESP32 over Bluetooth Low Energy (GATT)."""

    name: str = "ESP32-BLE"

    def __init__(
        self,
        device_name: str = "SmartElevator-ESP32",
        timeout_ms: int = 2500,
        allow_fallback: bool = True,
    ) -> None:
        self.device_name = device_name
        self.timeout_sec = max(0.5, timeout_ms / 1000.0)
        self.allow_fallback = allow_fallback
        self.fallback = SmartDestinationDispatchAllocator()

        self._ble_address: Optional[str] = None
        self._last_planned_routes: dict[int, list[int]] = {}
        self.remote_calls_succeeded: int = 0
        self.fallback_calls: int = 0

    async def _discover_device(self) -> Optional[str]:
        from bleak import BleakScanner

        device = await BleakScanner.find_device_by_name(
            self.device_name, timeout=self.timeout_sec
        )
        return device.address if device is not None else None

    async def _ble_exchange(self, payload_text: str) -> str:
        from bleak import BleakClient

        if self._ble_address is None:
            self._ble_address = await self._discover_device()
            if self._ble_address is None:
                raise ConnectionError(f"BLE device '{self.device_name}' not found during scan")

        reply_future: asyncio.Future[str] = asyncio.get_running_loop().create_future()

        def _on_notify(_sender: int, data: bytearray) -> None:
            if not reply_future.done():
                reply_future.set_result(data.decode("utf-8").strip())

        async with BleakClient(self._ble_address, timeout=self.timeout_sec) as client:
            await client.start_notify(BLE_NOTIFY_CHAR_UUID, _on_notify)
            await client.write_gatt_char(
                BLE_WRITE_CHAR_UUID,
                payload_text.encode("utf-8"),
                response=True,
            )
            try:
                reply = await asyncio.wait_for(reply_future, timeout=self.timeout_sec)
            except asyncio.TimeoutError:
                raw = await client.read_gatt_char(BLE_NOTIFY_CHAR_UUID)
                reply = raw.decode("utf-8").strip()
            await client.stop_notify(BLE_NOTIFY_CHAR_UUID)
            return reply

    def initialize(self, building: Building) -> None:
        self.fallback.initialize(building)
        self._last_planned_routes.clear()
        try:
            init_json = json.dumps(build_init_payload(building), separators=(",", ":"))
            asyncio.run(self._ble_exchange(init_json))
        except Exception as exc:
            if not self.allow_fallback:
                raise ConnectionError(f"BLE initialization failed: {exc}") from exc
            logger.warning("ESP32 BLE '%s' unavailable (%s); fallback armed.", self.device_name, exc)

    def get_planned_route(self, elevator_id: int) -> Optional[list[int]]:
        return self._last_planned_routes.get(elevator_id)

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        try:
            frame = f"{call.src},{call.target},{current_time:.2f}"
            reply = asyncio.run(self._ble_exchange(frame))
            parts = reply.split(",")
            elevator_id = int(parts[0])
            if elevator_id < 0 or not building.get_elevator(elevator_id).can_serve(call.src, call.target):
                raise ValueError(f"ESP32 BLE returned invalid elevator_id: {reply}")
            self.remote_calls_succeeded += 1
            return elevator_id
        except Exception as exc:
            if not self.allow_fallback:
                raise
            self.fallback_calls += 1
            logger.warning("ESP32 BLE allocation failed (%s); falling back locally.", exc)
            eid = self.fallback.allocate(call, building, current_time)
            route = self.fallback.get_planned_route(eid)
            if route is not None:
                self._last_planned_routes[eid] = route
            return eid
