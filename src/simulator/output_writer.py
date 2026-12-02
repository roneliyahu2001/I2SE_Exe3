"""Compliant CSV output exporters for allocated requests, elevator stops, and telemetry."""

from __future__ import annotations

import csv
from pathlib import Path

from src.core.models import CallRequest, StopEvent


class OutputWriter:
    """Exports simulation outputs strictly matching assignment CSV specifications.

    Primary Mandatory Outputs:
      1. `allocated_requests.csv`: `time,src,target,elevator_id`
      2. `elevator_stops.csv`: `time,floor,elevator_id`

    Companion Diagnostic Output:
      3. `simulation_trace.csv`: Detailed event, load, timing, and sensor telemetry.
    """

    @staticmethod
    def write_allocated_requests(calls: list[CallRequest], path: str | Path) -> Path:
        """Write allocated requests in exact `time,src,target,elevator_id` format."""
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        sorted_calls = sorted(calls, key=lambda c: (c.time, c.call_id))

        with out_path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(["time", "src", "target", "elevator_id"])
            for c in sorted_calls:
                if c.elevator_id is None:
                    raise ValueError(f"Call {c.call_id} was never assigned an elevator_id")
                writer.writerow([f"{c.time:.3f}", c.src, c.target, c.elevator_id])
        return out_path

    @staticmethod
    def write_elevator_stops(stops: list[StopEvent], path: str | Path) -> Path:
        """Write every elevator stop in exact `time,floor,elevator_id` format."""
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        sorted_stops = sorted(stops, key=lambda s: (s.time, s.elevator_id, s.floor))

        with out_path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            writer.writerow(["time", "floor", "elevator_id"])
            for s in sorted_stops:
                writer.writerow([f"{s.time:.3f}", s.floor, s.elevator_id])
        return out_path

    @staticmethod
    def write_trace(trace_rows: list[dict], path: str | Path) -> Path:
        """Write companion detailed telemetry trace CSV."""
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        fieldnames = [
            "time",
            "event_type",
            "elevator_id",
            "floor",
            "target_floor",
            "call_id",
            "onboard_count",
            "weight_kg",
            "wait_time",
            "journey_time",
            "door_obstructed",
            "vibration_g",
        ]
        with out_path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.DictWriter(fh, fieldnames=fieldnames)
            writer.writeheader()
            for row in trace_rows:
                writer.writerow(row)
        return out_path
