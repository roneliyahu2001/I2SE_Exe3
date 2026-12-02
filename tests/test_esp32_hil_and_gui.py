"""End-to-End Hardware-in-the-Loop (ESP32 Mock Server) and GUI API integration tests."""

from __future__ import annotations

import json
import threading
import urllib.request
from pathlib import Path

from src.allocators import ESP32BLEAllocator, ESP32WiFiAllocator, SmartDestinationDispatchAllocator
from src.core import SimulationConfig
from src.esp32_mock import start_mock_server_background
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

        # Switch scenario & allocator live
        req_cfg = urllib.request.Request(
            base + "/api/configure",
            data=json.dumps({"scenario": "morning_up_peak", "allocator": "scan_look"}).encode(),
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(req_cfg) as resp:
            updated = json.loads(resp.read().decode("utf-8"))
            assert updated["selected_scenario"] == "morning_up_peak"
            assert updated["selected_allocator"] == "scan_look"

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
    finally:
        ctrl.shutdown()
        srv.shutdown()
        srv.server_close()
