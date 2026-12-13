"""End-to-End Hardware-in-the-Loop (ESP32 Mock Server) and GUI API integration tests."""

from __future__ import annotations

import json
import threading
import urllib.request
from pathlib import Path

from src.allocators import ESP32BLEAllocator, ESP32WiFiAllocator, SmartDestinationDispatchAllocator
from src.allocators.esp32_allocator import (
    BLE_MAX_CHUNK_BYTES,
    build_ble_init_chunks,
    build_ble_state_chunks,
)
from src.core import Building, BuildingConfig, CallRequest, Direction, ElevatorConfig, ElevatorState, SimulationConfig
from src.esp32_mock import MockESP32State, start_mock_server_background
from src.generator import RequestGenerator
from src.gui.server import create_gui_server
from src.simulator import Simulator

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"


def test_esp32_wifi_hil_end_to_end_with_mock_server() -> None:
    """Spin up Mock ESP32 TCP server, run full PC Simulator over sockets, verify zero errors."""
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    # Use first 60 requests for fast yet thorough full-protocol HIL integration test
    calls = RequestGenerator(cfg).generate()[:60]

    mock_server, _ = start_mock_server_background(host="127.0.0.1", port=0)
    port = mock_server.server_address[1]

    try:
        esp_alloc = ESP32WiFiAllocator(
            host="127.0.0.1",
            port=port,
            timeout_ms=2000,
            allow_fallback=False,
        )
        sim_hil = Simulator(cfg, esp_alloc, dt=0.1, sensor_seed=555)
        sim_hil.load_requests(calls)
        res_hil = sim_hil.run()

        # Compare against local SmartDestinationDispatchAllocator (without idle parking)
        local_alloc = SmartDestinationDispatchAllocator(enable_idle_parking=False)
        sim_local = Simulator(cfg, local_alloc, dt=0.1, sensor_seed=555)
        sim_local.load_requests(calls)
        res_local = sim_local.run()

        assert res_hil.metrics.completed_requests == len(calls)
        assert esp_alloc.remote_calls_succeeded == len(calls)
        assert esp_alloc.fallback_calls == 0
        assert mock_server.esp32_state.allocations_handled == len(calls)
        # Fused 1-RTT protocol: 1 INIT + len(calls) ALLOCATE commands (instead of 1 + 2*N)
        assert mock_server.esp32_state.commands_handled == len(calls) + 1
        assert esp_alloc.reconnect_count == 1
        assert len(esp_alloc.compute_us_history) == len(calls)

        # HIL decisions over TCP JSON should produce identical high-quality metrics
        assert abs(res_hil.metrics.avg_wait_time - res_local.metrics.avg_wait_time) < 1.5
        assert abs(res_hil.metrics.avg_journey_time - res_local.metrics.avg_journey_time) < 2.0
    finally:
        mock_server.shutdown()
        mock_server.server_close()


def test_esp32_wifi_graceful_fallback_when_offline() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    calls = RequestGenerator(cfg).generate()[:10]

    # Port 1 is guaranteed closed/unreachable -> must fall back cleanly without crashing
    esp_alloc = ESP32WiFiAllocator(
        host="127.0.0.1",
        port=1,
        timeout_ms=100,
        allow_fallback=True,
    )
    sim = Simulator(cfg, esp_alloc, dt=0.1)
    sim.load_requests(calls)
    res = sim.run()

    assert res.metrics.completed_requests == len(calls)
    assert esp_alloc.fallback_calls == len(calls)


def test_esp32_ble_graceful_fallback_without_hardware(monkeypatch) -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    calls = RequestGenerator(cfg).generate()[:5]

    ble_alloc = ESP32BLEAllocator(
        device_name="NonExistent-ESP32-Test",
        timeout_ms=500,
        allow_fallback=True,
    )

    async def _mock_no_device(self):
        return None

    monkeypatch.setattr(ESP32BLEAllocator, "_discover_device", _mock_no_device)
    sim = Simulator(cfg, ble_alloc, dt=0.1)
    sim.load_requests(calls)
    res = sim.run()

    assert res.metrics.completed_requests == len(calls)
    assert ble_alloc.fallback_calls == len(calls)


class _MockBleakClient:
    """In-memory mock BleakClient speaking the exact ESP32 BLE GATT compact protocol (I/E/S/A)."""

    def __init__(self, address: str, timeout: float) -> None:
        self.address = address
        self.timeout = timeout
        self.is_connected = False
        self.connect_count = 0
        self.frames_received: list[str] = []
        self._notify_cb = None
        self._last_reply = b""

        # Shadow state matching esp32/src/main.cpp BLE handler
        self._min_f = 0
        self._max_f = 10
        self._lobby = 0
        self._elev_cfgs: list[ElevatorConfig] = []
        self._building: Building | None = None
        self._alloc = SmartDestinationDispatchAllocator(enable_idle_parking=False)

    async def connect(self) -> None:
        self.is_connected = True
        self.connect_count += 1

    async def disconnect(self) -> None:
        self.is_connected = False

    async def start_notify(self, _uuid: str, callback) -> None:
        self._notify_cb = callback

    async def stop_notify(self, _uuid: str) -> None:
        self._notify_cb = None

    async def read_gatt_char(self, _uuid: str) -> bytes:
        return self._last_reply

    async def write_gatt_char(self, _uuid: str, data: bytes, response: bool = True) -> None:
        frame = data.decode("utf-8").strip()
        assert len(data) <= 120, f"BLE frame exceeded 120B MTU safety limit: {len(data)}B ({frame})"
        self.frames_received.append(frame)
        reply = self._process_frame(frame)
        self._last_reply = reply.encode("utf-8")
        if self._notify_cb is not None:
            self._notify_cb(0, bytearray(self._last_reply))

    def _process_frame(self, frame: str) -> str:
        if frame.startswith("I:"):
            parts = [int(x) for x in frame[2:].split(",")]
            self._min_f, self._max_f, self._lobby = parts[0], parts[1], parts[2]
            self._elev_cfgs = []
            self._building = None
            return "OK,I"

        if frame.startswith("E:"):
            p = frame[2:].split(",")
            self._elev_cfgs.append(
                ElevatorConfig(
                    id=int(p[0]),
                    speed=float(p[1]) / 10.0,
                    open_time=float(p[2]) / 10.0,
                    close_time=float(p[3]) / 10.0,
                    start_time=float(p[4]) / 10.0,
                    stop_time=float(p[5]) / 10.0,
                    capacity_passengers=int(p[6]),
                    max_weight_kg=float(p[7]),
                    min_floor=int(p[8]),
                    max_floor=int(p[9]),
                    initial_floor=int(p[10]),
                )
            )
            self._building = Building(
                BuildingConfig("MockBLE", self._min_f, self._max_f, self._lobby),
                self._elev_cfgs,
            )
            self._alloc.initialize(self._building)
            return "OK,E"

        if frame.startswith("S:"):
            assert self._building is not None
            code_to_state = {
                0: ElevatorState.IDLE,
                1: ElevatorState.MOVING,
                2: ElevatorState.DOOR_OPENING,
                3: ElevatorState.DOOR_OPEN,
                4: ElevatorState.DOOR_CLOSING,
            }
            for rec in frame[2:].split(";"):
                if not rec:
                    continue
                f = rec.split(",")
                elev = self._building.get_elevator(int(f[0]))
                elev.current_floor = float(f[1]) / 10.0
                elev.state = code_to_state.get(int(f[2]), ElevatorState.IDLE)
                elev.direction = Direction(int(f[3]))
                elev.route_stops = [] if f[5] == "-" else [int(x) for x in f[5].split("/")]
            return "OK,S"

        if frame.startswith("A:"):
            assert self._building is not None
            p = frame[2:].split(",")
            req_id, src, target, call_t = int(p[0]), int(p[1]), int(p[2]), float(p[3])
            if src == target or call_t < 0.0:
                return "ERR,INVALID_CALL"
            call = CallRequest(call_id=req_id, time=call_t, src=src, target=target, weight_kg=75.0)
            eid = self._alloc.allocate(call, self._building, call_t)
            return f"{eid},4.20,145"

        return "ERR,UNKNOWN"


def test_esp32_ble_end_to_end_persistent_session_and_state_sync(monkeypatch) -> None:
    """Verify full BLE HIL session: single persistent connect, <120B chunks, live S: sync & A: alloc."""
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    calls = RequestGenerator(cfg).generate()[:30]

    created_clients: list[_MockBleakClient] = []

    def _factory(address: str, timeout: float) -> _MockBleakClient:
        c = _MockBleakClient(address, timeout)
        created_clients.append(c)
        return c

    ble_alloc = ESP32BLEAllocator(
        device_name="Mock-SmartElevator-ESP32",
        timeout_ms=1500,
        allow_fallback=False,
        client_factory=_factory,
    )

    async def _mock_discover(self):
        return "AA:BB:CC:DD:EE:FF"

    monkeypatch.setattr(ESP32BLEAllocator, "_discover_device", _mock_discover)

    sim = Simulator(cfg, ble_alloc, dt=0.1)
    sim.load_requests(calls)
    res = sim.run()

    assert res.metrics.completed_requests == len(calls)
    assert ble_alloc.remote_calls_succeeded == len(calls)
    assert ble_alloc.fallback_calls == 0
    assert ble_alloc.state_sync_frames_sent >= len(calls)
    assert len(created_clients) == 1
    assert created_clients[0].connect_count == 1  # Strictly persistent single connection!
    assert any(f.startswith("I:") for f in created_clients[0].frames_received)
    assert any(f.startswith("E:") for f in created_clients[0].frames_received)
    assert any(f.startswith("S:") for f in created_clients[0].frames_received)
    assert any(f.startswith("A:") for f in created_clients[0].frames_received)


def test_esp32_mock_server_rejects_invalid_allocate_inputs() -> None:
    """Mock ESP32 state handler rejects src == target and negative time with structured ERROR."""
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    state = MockESP32State()
    from src.allocators.esp32_allocator import build_init_payload

    b = Building(cfg.building, cfg.elevators)
    assert state.handle_command(build_init_payload(b))["status"] == "OK"

    resp_same = state.handle_command({"cmd": "ALLOCATE", "time": 1.0, "src": 5, "target": 5})
    assert resp_same["status"] == "ERROR"
    assert resp_same["elevator_id"] == -1

    resp_neg = state.handle_command({"cmd": "ALLOCATE", "time": -3.0, "src": 0, "target": 5})
    assert resp_neg["status"] == "ERROR"
    assert resp_neg["elevator_id"] == -1


def test_esp32_wifi_keeps_connection_alive_on_transient_timeout_and_skips_stale_seq() -> None:
    """Single timeout falls back locally WITHOUT dropping TCP, and skips late stale reply by seq."""
    import socketserver
    import time as _time

    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    calls = RequestGenerator(cfg).generate()[:5]
    state = MockESP32State()
    slow_call_triggered = {"done": False}

    class _SlowOnceHandler(socketserver.StreamRequestHandler):
        def handle(self) -> None:
            while True:
                raw = self.rfile.readline()
                if not raw:
                    break
                req = json.loads(raw.decode("utf-8"))
                # Delay ONLY the 2nd ALLOCATE slightly beyond client timeout (110ms > 80ms),
                # leaving plenty of margin (< 80ms) for the 3rd call to skip stale seq #2 and succeed.
                if req.get("cmd") == "ALLOCATE" and not slow_call_triggered["done"] and state.allocations_handled == 1:
                    slow_call_triggered["done"] = True
                    _time.sleep(0.11)
                resp = state.handle_command(req)
                self.wfile.write((json.dumps(resp, separators=(",", ":")) + "\n").encode("utf-8"))
                self.wfile.flush()

    class _ThreadedSrv(socketserver.ThreadingTCPServer):
        allow_reuse_address = True

    srv = _ThreadedSrv(("127.0.0.1", 0), _SlowOnceHandler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()

    try:
        esp = ESP32WiFiAllocator(
            host="127.0.0.1",
            port=srv.server_address[1],
            timeout_ms=80,
            allow_fallback=True,
            max_consecutive_timeouts=4,
            fallback_log_every=5,
        )
        sim = Simulator(cfg, esp, dt=0.1, sensor_seed=77)
        sim.load_requests(calls)
        res = sim.run()

        assert res.metrics.completed_requests == len(calls)
        assert esp.fallback_calls == 1
        assert esp.remote_calls_succeeded == len(calls) - 1
        # Crucial: TCP connection stayed alive across the transient timeout (no reconnect churn!)
        assert esp.reconnect_count == 1
        tel = esp.get_telemetry()
        assert tel["fallback_calls"] == 1
        assert tel["remote_calls_succeeded"] == len(calls) - 1
    finally:
        srv.shutdown()
        srv.server_close()


def test_esp32_wifi_reverse_listener_accepts_inbound_physical_esp32() -> None:
    """When host='0.0.0.0', simulator binds 0.0.0.0:<port> and accepts an outbound physical ESP32 client."""
    import socket as _socket

    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    calls = RequestGenerator(cfg).generate()[:12]

    # Pick an ephemeral free port >= 1024
    probe = _socket.socket(_socket.AF_INET, _socket.SOCK_STREAM)
    probe.bind(("127.0.0.1", 0))
    free_port = probe.getsockname()[1]
    probe.close()

    esp_alloc = ESP32WiFiAllocator(
        host="0.0.0.0",
        port=free_port,
        timeout_ms=1500,
        allow_fallback=True,
    )
    sim = Simulator(cfg, esp_alloc, dt=0.1, sensor_seed=99)
    sim.load_requests(calls)
    # Initialize binds 0.0.0.0:<free_port> non-blockingly while waiting for physical ESP32
    sim._ensure_initialized()
    assert esp_alloc.get_telemetry()["listening_on_lan"] is True

    # Simulate physical ESP32 dialing outbound to SERVER_IP:free_port
    esp_state = MockESP32State()
    stop_flag = threading.Event()

    def _simulated_physical_esp32() -> None:
        with _socket.create_connection(("127.0.0.1", free_port), timeout=2.0) as sock:
            rfile = sock.makefile("r", encoding="utf-8", newline="\n")
            while not stop_flag.is_set():
                line = rfile.readline()
                if not line:
                    break
                req = json.loads(line)
                resp = esp_state.handle_command(req)
                sock.sendall((json.dumps(resp, separators=(",", ":")) + "\n").encode("utf-8"))

    worker = threading.Thread(target=_simulated_physical_esp32, daemon=True)
    worker.start()
    # Give loopback TCP handshake a brief moment before running calls
    import time as _time
    _time.sleep(0.05)

    try:
        res = sim.run()
        assert res.metrics.completed_requests == len(calls)
        assert esp_alloc.remote_calls_succeeded == len(calls)
        assert esp_alloc.fallback_calls == 0
    finally:
        stop_flag.set()
        esp_alloc.close()


def test_gui_server_http_endpoints_and_live_injection() -> None:
    srv, ctrl = create_gui_server(CONFIG_DIR / "default_building.json", "smart", "127.0.0.1", 0)
    port = srv.server_address[1]
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()

    try:
        base = f"http://127.0.0.1:{port}"
        with urllib.request.urlopen(base + "/") as resp:
            assert resp.status == 200
            html = resp.read().decode("utf-8")
            assert "buildingCanvas" in html

        with urllib.request.urlopen(base + "/api/state") as resp:
            state = json.loads(resp.read().decode("utf-8"))
            assert state["selected_scenario"] == "default_building"
            assert len(state["building"]["elevators"]) == 4
            assert "fcfs" in state["available_allocators"]
            assert "esp32_ble" in state["available_allocators"]

        # Switch scenario & allocator live
        req_cfg = urllib.request.Request(
            base + "/api/configure",
            data=json.dumps({"scenario": "morning_up_peak", "allocator": "fcfs"}).encode(),
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(req_cfg) as resp:
            updated = json.loads(resp.read().decode("utf-8"))
            assert updated["selected_scenario"] == "morning_up_peak"
            assert updated["selected_allocator"] == "fcfs"

        # Inject a manual live call
        req_inj = urllib.request.Request(
            base + "/api/inject",
            data=json.dumps({"src": 0, "target": 12}).encode(),
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(req_inj) as resp:
            injected = json.loads(resp.read().decode("utf-8"))
            assert injected["last_injection"]["src"] == 0
            assert injected["last_injection"]["target"] == 12
            assert injected["last_injection"]["elevator_id"] is not None

        # Verify live CSV export endpoint (combined + requests + stops)
        for fmt in ("combined", "requests", "stops"):
            with urllib.request.urlopen(f"{base}/api/export?format={fmt}") as resp:
                assert resp.status == 200
                assert "text/csv" in resp.headers.get("Content-Type", "")
                body = resp.read().decode("utf-8")
                if fmt == "combined":
                    assert "REQUEST," in body
                elif fmt == "requests":
                    assert "time,src,target,elevator_id" in body
                else:
                    assert "time,floor,elevator_id" in body
    finally:
        ctrl.shutdown()
        srv.shutdown()
        srv.server_close()
