"""Compliant CSV output exporters for allocated requests, elevator stops, and telemetry."""

from __future__ import annotations

import csv
from pathlib import Path

from src.core.models import CallRequest, StopEvent


class OutputWriter:
    """Exports simulation outputs strictly matching assignment CSV specifications.

    Dual-Format Mandatory Outputs (100% Requirement #10 compliance):
      1. Dedicated clean CSVs:
         - `allocated_requests.csv`: `time,src,target,elevator_id`
         - `elevator_stops.csv`: `time,floor,elevator_id`
      2. Chronologically interleaved combined CSV (`combined_simulation_output.csv`
         and alias `simulation_output.csv`):
         - Request allocations: `REQUEST,time,src,target,elevator_id`
         - Elevator stops: `STOP,time,floor,elevator_id`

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
    def write_combined_output(
        calls: list[CallRequest],
        stops: list[StopEvent],
        path: str | Path,
        alias_path: str | Path | None = None,
    ) -> Path:
        """Write chronologically interleaved REQUEST + STOP lines (Requirement #10 unified format).

        Line schemas:
          - `REQUEST,time,src,target,elevator_id` (preserving exact original request timestamp)
          - `STOP,time,floor,elevator_id`
        """
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)

        # Tuple sort key: (timestamp, record_priority [0=REQUEST before 1=STOP], tiebreaker)
        records: list[tuple[float, int, int, list[object]]] = []
        for c in calls:
            if c.elevator_id is None:
                raise ValueError(f"Call {c.call_id} was never assigned an elevator_id")
            records.append(
                (c.time, 0, c.call_id, ["REQUEST", f"{c.time:.3f}", c.src, c.target, c.elevator_id])
            )
        for idx, s in enumerate(stops):
            records.append(
                (s.time, 1, idx, ["STOP", f"{s.time:.3f}", s.floor, s.elevator_id])
            )

        records.sort(key=lambda item: (item[0], item[1], item[2]))

        with out_path.open("w", newline="", encoding="utf-8") as fh:
            writer = csv.writer(fh)
            for _, _, _, row in records:
                writer.writerow(row)

        if alias_path is not None:
            ap = Path(alias_path)
            ap.parent.mkdir(parents=True, exist_ok=True)
            ap.write_text(out_path.read_text(encoding="utf-8"), encoding="utf-8")

        return out_path

    @staticmethod
    def format_combined_csv_text(
        calls: list[CallRequest],
        stops: list[StopEvent],
    ) -> str:
        """Serialize chronologically interleaved REQUEST + STOP rows directly to a CSV string."""
        import io

        buf = io.StringIO()
        writer = csv.writer(buf)
        records: list[tuple[float, int, int, list[object]]] = []
        for c in calls:
            if c.elevator_id is None:
                continue
            records.append(
                (c.time, 0, c.call_id, ["REQUEST", f"{c.time:.3f}", c.src, c.target, c.elevator_id])
            )
        for idx, s in enumerate(stops):
            records.append(
                (s.time, 1, idx, ["STOP", f"{s.time:.3f}", s.floor, s.elevator_id])
            )
        records.sort(key=lambda item: (item[0], item[1], item[2]))
        for _, _, _, row in records:
            writer.writerow(row)
        return buf.getvalue()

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
