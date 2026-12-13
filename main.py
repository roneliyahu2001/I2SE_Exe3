#!/usr/bin/env python3
"""Command-Line Interface for the End-to-End Smart Elevator Allocation System (I2SE Ex3)."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from src.allocators import AllocatorFactory
from src.core import SimulationConfig
from src.generator import RequestGenerator
from src.simulator import Simulator


def cmd_generate(args: argparse.Namespace) -> int:
    """Generate a time-based `time,src,target` request CSV from a JSON scenario config."""
    config = SimulationConfig.from_json(args.config)
    generator = RequestGenerator(config)
    calls = generator.generate()
    out_path = Path(args.output) if args.output else Path("data/requests") / f"{config.scenario_name}.csv"
    RequestGenerator.save_csv(calls, out_path)
    print(f"[generate] Scenario '{config.scenario_name}': wrote {len(calls)} calls to {out_path}")
    return 0


def cmd_simulate(args: argparse.Namespace) -> int:
    """Run a full building simulation and export required CSV outputs."""
    config = SimulationConfig.from_json(args.config)
    if args.requests:
        calls = RequestGenerator.load_csv(
            args.requests,
            sensor_cfg=config.sensors,
            seed=config.generator.random_seed,
            config=config,
        )
    else:
        calls = RequestGenerator(config).generate()

    allocator_name = args.allocator
    if allocator_name == "auto":
        mode = config.esp32.mode
        allocator_name = "smart" if mode == "local" else f"esp32_{mode}"

    allocator = AllocatorFactory.create(allocator_name, config=config)
    if args.esp32_host and hasattr(allocator, "host"):
        allocator.host = args.esp32_host
    sim = Simulator(config=config, allocator=allocator, dt=args.dt)
    sim.load_requests(calls)
    result = sim.run()

    out_dir = Path(args.output_dir)
    exported = result.export_csvs(out_dir, include_combined=not args.no_combined)

    m = result.metrics
    print(f"\n=== Simulation Summary: {m.scenario_name} [{m.allocator_name}] ===")
    print(f"  Completed Requests : {m.completed_requests} / {m.total_requests}")
    print(f"  Avg Wait Time      : {m.avg_wait_time:.2f} s  (p95: {m.p95_wait_time:.2f} s, max: {m.max_wait_time:.2f} s)")
    print(f"  Avg Ride Time      : {m.avg_ride_time:.2f} s")
    print(f"  Avg Journey Time   : {m.avg_journey_time:.2f} s  (p95: {m.p95_journey_time:.2f} s)")
    print(f"  Total Stops        : {m.total_stops}  (Floors traveled: {m.total_floors_traveled:.1f})")
    print(f"  Door Obstructions  : {m.door_obstructions}")
    print(f"  Allocator Compute  : {m.wall_compute_ms:.2f} ms total")
    tel = allocator.get_telemetry()
    if tel is not None:
        print(
            f"  ESP32 Telemetry    : remote_succeeded={tel['remote_calls_succeeded']}, "
            f"fallback_calls={tel['fallback_calls']}, avg_rtt={tel['avg_rtt_ms']:.2f} ms, "
            f"avg_compute={tel['avg_compute_us']} us"
        )
    print("  Exported Files:")
    for label, path in exported.items():
        print(f"    - {label}: {path}")
    if args.json_out:
        Path(args.json_out).write_text(json.dumps(m.to_dict(), indent=2), encoding="utf-8")
    return 0


def cmd_gui(args: argparse.Namespace) -> int:
    """Launch the real-time interactive HTML5 Canvas web visualization dashboard."""
    from src.gui.server import launch_gui_server

    launch_gui_server(
        config_path=Path(args.config),
        allocator_name=args.allocator,
        host=args.host,
        port=args.port,
        open_browser=not args.no_browser,
        esp32_host=args.esp32_host,
    )
    return 0


def cmd_mock_esp32(args: argparse.Namespace) -> int:
    """Run the local PC Mock ESP32 TCP/JSON server for hardware-in-the-loop testing."""
    from src.esp32_mock.mock_esp32_server import run_mock_server

    run_mock_server(host=args.host, port=args.port)
    return 0


def cmd_benchmark(args: argparse.Namespace) -> int:
    """Run the full multi-scenario benchmark suite and generate charts."""
    from scripts.run_benchmarks import run_all_benchmarks

    run_all_benchmarks()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="smart-elevator",
        description="End-to-End Smart Elevator Allocation System (I2SE Ex3)",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_gen = sub.add_parser("generate", help="Generate time-based request CSV from JSON config")
    p_gen.add_argument("-c", "--config", required=True, help="Path to scenario JSON config")
    p_gen.add_argument("-o", "--output", default=None, help="Output CSV path")
    p_gen.set_defaults(func=cmd_generate)

    p_sim = sub.add_parser("simulate", help="Run simulation and export required CSV outputs")
    p_sim.add_argument("-c", "--config", default="config/default_building.json", help="Scenario JSON config")
    p_sim.add_argument("-r", "--requests", default=None, help="Optional input request CSV (time,src,target)")
    p_sim.add_argument(
        "-a",
        "--allocator",
        default="smart",
        choices=["smart", "scan_look", "nearest", "fcfs", "esp32_wifi", "esp32_ble", "auto"],
        help="Allocation strategy",
    )
    p_sim.add_argument("-o", "--output-dir", default="output", help="Directory for output CSVs")
    p_sim.add_argument("--dt", type=float, default=0.1, help="Time step in seconds (default 0.1)")
    p_sim.add_argument(
        "--no-combined",
        action="store_true",
        help="Skip writing combined_simulation_output.csv (write separate CSVs only)",
    )
    p_sim.add_argument("--json-out", default=None, help="Optional JSON KPI summary output path")
    p_sim.add_argument(
        "--esp32-host",
        default=None,
        help="Optional physical ESP32 IP override (e.g. 172.20.10.4 on hotspot)",
    )
    p_sim.set_defaults(func=cmd_simulate)

    p_gui = sub.add_parser("gui", help="Launch interactive real-time simulation web GUI")
    p_gui.add_argument("-c", "--config", default="config/default_building.json", help="Initial scenario JSON")
    p_gui.add_argument("-a", "--allocator", default="smart", help="Initial allocator")
    p_gui.add_argument("--host", default="0.0.0.0", help="Bind host (default 0.0.0.0 for LAN/hotspot)")
    p_gui.add_argument("--port", type=int, default=8080, help="HTTP port")
    p_gui.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    p_gui.add_argument(
        "--esp32-host",
        default=None,
        help="Optional physical ESP32 IP override (e.g. 172.20.10.4 on hotspot)",
    )
    p_gui.set_defaults(func=cmd_gui)

    p_esp = sub.add_parser("mock-esp32", help="Run local Mock ESP32 TCP server")
    p_esp.add_argument("--host", default="0.0.0.0", help="Bind host (default 0.0.0.0 for LAN/hotspot)")
    p_esp.add_argument("--port", type=int, default=8765, help="TCP port")
    p_esp.set_defaults(func=cmd_mock_esp32)

    p_bench = sub.add_parser("benchmark", help="Run all scenario benchmarks and generate charts")
    p_bench.set_defaults(func=cmd_benchmark)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
