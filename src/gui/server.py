"""Zero-dependency multithreaded HTTP server powering the interactive HTML5 Canvas GUI."""

from __future__ import annotations

import json
import threading
import time
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

from src.allocators import AllocatorFactory
from src.core import SimulationConfig
from src.generator import RequestGenerator
from src.simulator import OutputWriter, Simulator

STATIC_DIR = Path(__file__).resolve().parent / "static"
CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"


class SimulationController:
    """Thread-safe controller managing a live Simulator instance for the web dashboard."""

    def __init__(
        self,
        config_path: Path,
        allocator_name: str = "smart",
        dt: float = 0.1,
        esp32_host: str | None = None,
    ) -> None:
        self._lock = threading.RLock()
        self._dt = dt
        self._running = False
        self._speed = 4.0
        self._stop_event = threading.Event()
        self._config_path = Path(config_path)
        self._allocator_name = allocator_name
        self._esp32_host = esp32_host
        self._last_injection: dict[str, Any] | None = None

        self._config: SimulationConfig
        self._sim: Simulator
        self._load_scenario(self._config_path, self._allocator_name)

        self._worker = threading.Thread(target=self._loop, daemon=True, name="sim-gui-loop")
        self._worker.start()

    @staticmethod
    def available_scenarios() -> list[str]:
        """List all valid scenario JSON stems inside `config/`."""
        if not CONFIG_DIR.exists():
            return []
        return sorted(
            p.stem for p in CONFIG_DIR.glob("*.json") if p.name != "simulation_schema.json"
        )

    def _load_scenario(self, config_path: Path, allocator_name: str) -> None:
        with self._lock:
            if hasattr(self, "_sim") and self._sim is not None:
                try:
                    self._sim.allocator.close()
                except Exception:
                    pass
            self._config_path = config_path
            self._allocator_name = allocator_name
            self._config = SimulationConfig.from_json(config_path)
            allocator = AllocatorFactory.create(allocator_name, config=self._config)
            if self._esp32_host and hasattr(allocator, "host"):
                allocator.host = self._esp32_host
            self._sim = Simulator(config=self._config, allocator=allocator, dt=self._dt)
            calls = RequestGenerator(self._config).generate()
            self._sim.load_requests(calls)
            self._running = False
            self._last_injection = None

    def _loop(self) -> None:
        tick_sec = 0.04  # 25 Hz state tick -> smooth 60fps client interpolation
        sim_accum = 0.0
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            with self._lock:
                is_running = self._running
                speed = self._speed
                dt = self._dt

            if is_running:
                # Cap accumulated debt so slow remote HIL (e.g., Wokwi @ 45% speed) never snowballs
                sim_accum = min(sim_accum + tick_sec * speed, dt * 10.0)
                steps = min(int(sim_accum / dt), 40)
                for _ in range(steps):
                    # Acquire lock per single step so HTTP /api/state & /api/control never starve
                    with self._lock:
                        if not self._running:
                            sim_accum = 0.0
                            break
                        if not self._sim.has_remaining_work:
                            self._running = False
                            sim_accum = 0.0
                            break
                        self._sim.step()
                        sim_accum = max(0.0, sim_accum - dt)
                    # Yield tick early if remote socket I/O already consumed the frame budget
                    if (time.monotonic() - t0) >= 0.045:
                        break
            else:
                sim_accum = 0.0

            elapsed = time.monotonic() - t0
            sleep_for = max(0.005, tick_sec - elapsed)
            self._stop_event.wait(sleep_for)

    def get_state(self) -> dict[str, Any]:
        with self._lock:
            snap = self._sim.get_state_snapshot()
            snap["running"] = self._running
            snap["speed"] = self._speed
            snap["selected_scenario"] = self._config_path.stem
            snap["selected_allocator"] = self._allocator_name
            snap["available_scenarios"] = self.available_scenarios()
            snap["available_allocators"] = [
                "smart",
                "scan_look",
                "nearest",
                "fcfs",
                "esp32_wifi",
                "esp32_ble",
            ]
            snap["last_injection"] = self._last_injection
            return snap

    def export_csv(self, fmt: str = "combined") -> tuple[str, str]:
        """Generate downloadable CSV content and filename from current simulation state."""
        import csv
        import io

        with self._lock:
            calls = sorted(
                self._sim.metrics.allocated_calls, key=lambda c: (c.time, c.call_id)
            )
            stops = sorted(
                self._sim.metrics.stop_events, key=lambda s: (s.time, s.elevator_id, s.floor)
            )
            scen = self._config_path.stem
            alg = self._allocator_name

            if fmt == "requests":
                buf = io.StringIO()
                w = csv.writer(buf)
                w.writerow(["time", "src", "target", "elevator_id"])
                for c in calls:
                    if c.elevator_id is not None:
                        w.writerow([f"{c.time:.3f}", c.src, c.target, c.elevator_id])
                return f"{scen}_{alg}_allocated_requests.csv", buf.getvalue()

            if fmt == "stops":
                buf = io.StringIO()
                w = csv.writer(buf)
                w.writerow(["time", "floor", "elevator_id"])
                for s in stops:
                    w.writerow([f"{s.time:.3f}", s.floor, s.elevator_id])
                return f"{scen}_{alg}_elevator_stops.csv", buf.getvalue()

            text = OutputWriter.format_combined_csv_text(calls, stops)
            return f"{scen}_{alg}_combined_simulation_output.csv", text

    def control(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            action = payload.get("action")
            if action == "play":
                self._running = True
            elif action == "pause":
                self._running = False
            elif action == "toggle":
                self._running = not self._running
            elif action == "step":
                self._running = False
                self._sim.step()
            elif action == "reset":
                self._load_scenario(self._config_path, self._allocator_name)

            if "speed" in payload:
                self._speed = max(0.5, min(50.0, float(payload["speed"])))
            return self.get_state()

    def configure(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            scenario = payload.get("scenario", self._config_path.stem)
            allocator = payload.get("allocator", self._allocator_name)
            candidate_path = CONFIG_DIR / f"{scenario}.json"
            if not candidate_path.exists():
                raise ValueError(f"Scenario not found: {scenario}")
            self._load_scenario(candidate_path, allocator)
            return self.get_state()

    def inject(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            src = int(payload["src"])
            target = int(payload["target"])
            call = self._sim.inject_call(src=src, target=target)
            self._last_injection = {
                "call_id": call.call_id,
                "src": call.src,
                "target": call.target,
                "elevator_id": call.elevator_id,
                "time": call.time,
            }
            return self.get_state()

    def shutdown(self) -> None:
        self._stop_event.set()
        with self._lock:
            try:
                self._sim.allocator.close()
            except Exception:
                pass


def create_gui_server(
    config_path: Path,
    allocator_name: str = "smart",
    host: str = "0.0.0.0",
    port: int = 8080,
    esp32_host: str | None = None,
) -> tuple[ThreadingHTTPServer, SimulationController]:
    """Instantiate the HTTP server and SimulationController without blocking."""
    controller = SimulationController(
        config_path=config_path,
        allocator_name=allocator_name,
        esp32_host=esp32_host,
    )

    class DashboardHandler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return None

        def _send_json(self, data: dict[str, Any], status: int = HTTPStatus.OK) -> None:
            body = json.dumps(data).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            return json.loads(raw.decode("utf-8"))

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path

            if path in ("/", "/index.html"):
                html_path = STATIC_DIR / "index.html"
                body = html_path.read_bytes()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/api/state":
                self._send_json(controller.get_state())
                return

            if path == "/api/export":
                qs = parse_qs(parsed.query)
                fmt = qs.get("format", ["combined"])[0]
                filename, csv_text = controller.export_csv(fmt=fmt)
                body = csv_text.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/csv; charset=utf-8")
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return

            if path == "/api/health":
                self._send_json({"status": "ok"})
                return

            self.send_error(HTTPStatus.NOT_FOUND, "Not Found")

        def do_POST(self) -> None:
            try:
                payload = self._read_json()
                if self.path == "/api/control":
                    self._send_json(controller.control(payload))
                    return
                if self.path == "/api/configure":
                    self._send_json(controller.configure(payload))
                    return
                if self.path == "/api/inject":
                    self._send_json(controller.inject(payload))
                    return
                self.send_error(HTTPStatus.NOT_FOUND, "Not Found")
            except Exception as exc:
                self._send_json({"error": str(exc)}, status=HTTPStatus.BAD_REQUEST)

    server = ThreadingHTTPServer((host, port), DashboardHandler)
    return server, controller


def launch_gui_server(
    config_path: Path,
    allocator_name: str = "smart",
    host: str = "0.0.0.0",
    port: int = 8080,
    open_browser: bool = True,
    esp32_host: str | None = None,
) -> None:
    """Start the interactive GUI web server and block until Ctrl+C."""
    server, controller = create_gui_server(
        config_path=config_path,
        allocator_name=allocator_name,
        host=host,
        port=port,
        esp32_host=esp32_host,
    )
    browser_host = "127.0.0.1" if host in ("0.0.0.0", "::") else host
    url = f"http://{browser_host}:{port}"
    print(f"[gui] Smart Elevator Live Dashboard bound to {host}:{port} -> open {url}")
    print("[gui] Press Ctrl+C to stop.")
    if open_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[gui] Shutting down...")
    finally:
        controller.shutdown()
        server.server_close()
