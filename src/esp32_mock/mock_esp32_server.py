"""Faithful PC-side Mock ESP32 TCP/JSON Server speaking the exact ESP32 firmware protocol."""

from __future__ import annotations

import json
import socketserver
import threading
import time
from typing import Any, Optional

from src.allocators.smart_dd import SmartDestinationDispatchAllocator
from src.core.building import Building
from src.core.config import BuildingConfig, ElevatorConfig
from src.core.models import CallRequest, Direction, ElevatorState


class MockESP32State:
    """In-memory shadow state mirroring `esp32/src/main.cpp` on the host machine."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.building: Optional[Building] = None
        self.allocator = SmartDestinationDispatchAllocator(enable_idle_parking=False)
        self.commands_handled: int = 0
        self.allocations_handled: int = 0

    @staticmethod
    def _parse_rider_call(raw: Any, call_id: int, elevator_id: int) -> CallRequest:
        """Parse either legacy verbose dict or compact `[src, target, time, weight_kg]` array."""
        if isinstance(raw, (list, tuple)):
            return CallRequest(
                call_id=call_id,
                src=int(raw[0]),
                target=int(raw[1]),
                time=float(raw[2]),
                weight_kg=float(raw[3]) if len(raw) > 3 else 75.0,
                elevator_id=elevator_id,
            )
        return CallRequest(
            call_id=call_id,
            time=float(raw["time"]),
            src=int(raw["src"]),
            target=int(raw["target"]),
            weight_kg=float(raw.get("weight_kg", 75.0)),
            elevator_id=elevator_id,
        )

    def _apply_elevators_state(self, elevators_payload: list[dict[str, Any]]) -> None:
        """Apply full or delta elevator state updates (supports both verbose and compact keys)."""
        assert self.building is not None
        code_to_state = {
            0: ElevatorState.IDLE,
            1: ElevatorState.MOVING,
            2: ElevatorState.DOOR_OPENING,
            3: ElevatorState.DOOR_OPEN,
            4: ElevatorState.DOOR_CLOSING,
        }
        for eo in elevators_payload:
            elev = self.building.get_elevator(int(eo["id"]))
            cur_floor = eo["current_floor"] if "current_floor" in eo else eo.get("f", 0.0)
            direction = eo["direction"] if "direction" in eo else eo.get("d", 0)
            is_moving = eo["is_moving"] if "is_moving" in eo else bool(eo.get("m", 0))
            rem_door = (
                eo["remaining_door_time"] if "remaining_door_time" in eo else eo.get("rd", 0.0)
            )
            stops = eo["route_stops"] if "route_stops" in eo else eo.get("s", [])
            onboard_raw = eo["onboard"] if "onboard" in eo else eo.get("o", [])
            waiting_raw = eo["waiting"] if "waiting" in eo else eo.get("w", [])

            elev.current_floor = float(cur_floor)
            elev.direction = Direction(int(direction))
            if "st" in eo:
                elev.state = code_to_state.get(int(eo["st"]), ElevatorState.IDLE)
                elev._door_timer = float(eo.get("dt", rem_door))
            else:
                rem_door_f = float(rem_door)
                elev.state = (
                    ElevatorState.MOVING
                    if bool(is_moving)
                    else (ElevatorState.DOOR_CLOSING if rem_door_f > 0 else ElevatorState.IDLE)
                )
                elev._door_timer = rem_door_f
            elev.route_stops = [int(f) for f in stops]
            elev.onboard = [
                self._parse_rider_call(p, idx, elev.id)
                for idx, p in enumerate(onboard_raw, start=1)
            ]
            elev.assigned_waiting = [
                self._parse_rider_call(w, idx + 1000, elev.id)
                for idx, w in enumerate(waiting_raw, start=1)
            ]

    @staticmethod
    def _with_seq(resp: dict[str, Any], req: dict[str, Any]) -> dict[str, Any]:
        if "seq" in req:
            resp["seq"] = req["seq"]
        return resp

    def handle_command(self, req: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            self.commands_handled += 1
            cmd = req.get("cmd", "")

            if cmd == "PING":
                return self._with_seq(
                    {
                        "status": "OK",
                        "device": "MockESP32-SmartElevator",
                        "elevators": len(self.building.elevators) if self.building else 0,
                    },
                    req,
                )

            if cmd == "INIT":
                b_cfg = BuildingConfig(
                    name="ESP32ShadowBuilding",
                    min_floor=int(req["min_floor"]),
                    max_floor=int(req["max_floor"]),
                    lobby_floor=int(req.get("lobby_floor", 0)),
                )
                elev_cfgs = [
                    ElevatorConfig(
                        id=int(e["id"]),
                        speed=float(e["speed"]),
                        open_time=float(e["open_time"]),
                        close_time=float(e["close_time"]),
                        start_time=float(e["start_time"]),
                        stop_time=float(e["stop_time"]),
                        capacity_passengers=int(e["capacity_passengers"]),
                        max_weight_kg=float(e["max_weight_kg"]),
                        initial_floor=int(e.get("initial_floor", b_cfg.lobby_floor)),
                        min_floor=int(e["min_floor"]),
                        max_floor=int(e["max_floor"]),
                    )
                    for e in req["elevators"]
                ]
                self.building = Building(b_cfg, elev_cfgs)
                self.allocator.initialize(self.building)
                return self._with_seq(
                    {"status": "OK", "elevators": len(self.building.elevators)},
                    req,
                )

            if cmd == "STATE":
                if self.building is None:
                    return self._with_seq(
                        {"status": "ERROR", "error": "Not initialized (send INIT first)"},
                        req,
                    )
                self._apply_elevators_state(req.get("elevators", []))
                return self._with_seq({"status": "OK"}, req)

            if cmd == "ALLOCATE":
                if self.building is None:
                    return self._with_seq(
                        {
                            "status": "ERROR",
                            "error": "Not initialized (send INIT first)",
                            "elevator_id": -1,
                        },
                        req,
                    )

                if "elevators" in req:
                    self._apply_elevators_state(req["elevators"])

                call_time = float(req.get("time", -1.0))
                src = int(req.get("src", 0))
                target = int(req.get("target", 0))
                weight_kg = float(req.get("weight_kg", 75.0))

                if src == target:
                    return self._with_seq(
                        {
                            "status": "ERROR",
                            "error": f"Invalid ALLOCATE: src ({src}) cannot equal target ({target})",
                            "elevator_id": -1,
                        },
                        req,
                    )
                if call_time < 0.0:
                    return self._with_seq(
                        {
                            "status": "ERROR",
                            "error": f"Invalid ALLOCATE: negative time ({call_time})",
                            "elevator_id": -1,
                        },
                        req,
                    )
                if weight_kg <= 0.0:
                    return self._with_seq(
                        {
                            "status": "ERROR",
                            "error": f"Invalid ALLOCATE: weight_kg ({weight_kg}) must be positive",
                            "elevator_id": -1,
                        },
                        req,
                    )
                if not self.building.eligible_elevators(src, target):
                    return self._with_seq(
                        {
                            "status": "ERROR",
                            "error": f"No eligible elevator serves {src} -> {target}",
                            "elevator_id": -1,
                        },
                        req,
                    )

                t0 = time.perf_counter()
                call = CallRequest(
                    call_id=self.allocations_handled + 1,
                    time=call_time,
                    src=src,
                    target=target,
                    weight_kg=weight_kg,
                )
                eid = self.allocator.allocate(call, self.building, call.time)
                route = self.allocator.get_planned_route(eid) or []
                compute_us = int((time.perf_counter() - t0) * 1_000_000)

                elev = self.building.get_elevator(eid)
                est_wait = round(
                    elev.estimate_travel_time(elev.current_floor, call.src) + elev.config.open_time,
                    2,
                )
                self.allocations_handled += 1
                return self._with_seq(
                    {
                        "status": "OK",
                        "elevator_id": eid,
                        "estimated_wait": est_wait,
                        "compute_us": compute_us,
                        "route": route,
                    },
                    req,
                )

            return self._with_seq({"status": "ERROR", "error": f"Unknown command: {cmd}"}, req)


class MockESP32TCPServer(socketserver.ThreadingTCPServer):
    """Threaded TCP server mimicking the ESP32 WiFi JSON socket interface."""

    allow_reuse_address = True

    def __init__(self, server_address: tuple[str, int]) -> None:
        self.esp32_state = MockESP32State()
        super().__init__(server_address, _MockESP32Handler)


class _MockESP32Handler(socketserver.StreamRequestHandler):
    def handle(self) -> None:
        server: MockESP32TCPServer = self.server  # type: ignore[assignment]
        while True:
            raw_line = self.rfile.readline()
            if not raw_line:
                break
            line = raw_line.decode("utf-8").strip()
            if not line:
                continue
            try:
                req = json.loads(line)
                resp = server.esp32_state.handle_command(req)
            except Exception as exc:
                resp = {"status": "ERROR", "error": str(exc)}
            out = (json.dumps(resp, separators=(",", ":")) + "\n").encode("utf-8")
            self.wfile.write(out)
            self.wfile.flush()


def start_mock_server_background(
    host: str = "127.0.0.1",
    port: int = 0,
) -> tuple[MockESP32TCPServer, threading.Thread]:
    """Start MockESP32TCPServer on a background daemon thread (ideal for tests & CI)."""
    server = MockESP32TCPServer((host, port))
    thread = threading.Thread(target=server.serve_forever, daemon=True, name="mock-esp32")
    thread.start()
    return server, thread


def run_mock_server(host: str = "0.0.0.0", port: int = 8765) -> None:
    """Run the Mock ESP32 server in the foreground until Ctrl+C."""
    server = MockESP32TCPServer((host, port))
    print(f"[mock-esp32] Listening on tcp://{host}:{port} (exact ESP32 JSON wire protocol)")
    print("[mock-esp32] Press Ctrl+C to stop.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[mock-esp32] Shutting down...")
    finally:
        server.shutdown()
        server.server_close()
