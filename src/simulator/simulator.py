"""Core building & elevator discrete-time simulator engine with strict online allocation."""

from __future__ import annotations

import copy
import random
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

from src.allocators.base import Allocator
from src.core.building import Building
from src.core.config import SimulationConfig
from src.core.models import CallRequest, SimulationMetrics, StopEvent
from src.simulator.metrics import MetricsCollector
from src.simulator.output_writer import OutputWriter


@dataclass
class SimulationResult:
    """Full output bundle returned after a simulation run completes."""

    metrics: SimulationMetrics
    allocated_calls: list[CallRequest]
    stop_events: list[StopEvent]
    trace_rows: list[dict]

    def export_csvs(
        self,
        output_dir: str | Path,
        include_combined: bool = True,
    ) -> dict[str, Path]:
        """Export mandatory CSVs (separate + optional combined) and telemetry trace."""
        out = Path(output_dir)
        out.mkdir(parents=True, exist_ok=True)
        paths: dict[str, Path] = {
            "allocated_requests": OutputWriter.write_allocated_requests(
                self.allocated_calls, out / "allocated_requests.csv"
            ),
            "elevator_stops": OutputWriter.write_elevator_stops(
                self.stop_events, out / "elevator_stops.csv"
            ),
            "simulation_trace": OutputWriter.write_trace(
                self.trace_rows, out / "simulation_trace.csv"
            ),
        }
        if include_combined:
            combined_path = out / "combined_simulation_output.csv"
            alias_path = out / "simulation_output.csv"
            OutputWriter.write_combined_output(
                self.allocated_calls,
                self.stop_events,
                combined_path,
                alias_path=alias_path,
            )
            paths["combined_simulation_output"] = combined_path
            paths["simulation_output"] = alias_path
        return paths


class Simulator:
    """Time-stepped online elevator simulation engine.

    Enforces strict online arrival semantics: calls remain hidden in `_pending_queue`
    until `current_time >= call.time`, ensuring zero lookahead by any allocator.
    """

    def __init__(
        self,
        config: SimulationConfig,
        allocator: Allocator,
        dt: float = 0.1,
        sensor_seed: Optional[int] = None,
    ) -> None:
        if dt <= 0:
            raise ValueError("Simulation step dt must be strictly positive")

        self.config: SimulationConfig = config
        self.allocator: Allocator = allocator
        self.dt: float = dt
        self.building: Building = Building(config.building, config.elevators)
        self.metrics: MetricsCollector = MetricsCollector(
            scenario_name=config.scenario_name,
            allocator_name=allocator.name,
        )

        seed = config.generator.random_seed + 1000 if sensor_seed is None else sensor_seed
        self._rng: random.Random = random.Random(seed)

        self.current_time: float = 0.0
        self._pending_queue: list[CallRequest] = []
        self._pending_idx: int = 0
        self._next_call_id: int = 1
        self._initialized: bool = False
        self._wall_alloc_ms: float = 0.0

    def _validate_call(self, call: CallRequest) -> None:
        """Fail-Fast validation ensuring every request is physically feasible in this building."""
        if call.time < 0.0:
            raise ValueError(f"Call #{call.call_id}: time ({call.time}) must be non-negative")
        if call.src == call.target:
            raise ValueError(
                f"Call #{call.call_id}: src ({call.src}) must differ from target ({call.target})"
            )
        if not self.building.is_valid_floor(call.src) or not self.building.is_valid_floor(call.target):
            raise ValueError(
                f"Call #{call.call_id}: floors ({call.src} -> {call.target}) out of building "
                f"bounds [{self.building.min_floor}, {self.building.max_floor}]"
            )
        eligible = self.building.eligible_elevators(call.src, call.target)
        if not eligible:
            raise ValueError(
                f"Call #{call.call_id}: no elevator in '{self.building.config.name}' can serve "
                f"route {call.src} -> {call.target}"
            )
        max_weight_cap = max(e.config.max_weight_kg for e in eligible)
        if call.weight_kg > max_weight_cap:
            raise ValueError(
                f"Call #{call.call_id}: passenger weight {call.weight_kg} kg exceeds max "
                f"eligible elevator weight limit ({max_weight_cap} kg)"
            )

    def load_requests(self, calls: list[CallRequest]) -> None:
        """Load and Fail-Fast validate chronologically sorted requests."""
        cloned = [copy.deepcopy(c) for c in calls]
        for idx, c in enumerate(cloned, start=1):
            c.call_id = idx
            self._validate_call(c)

        cloned.sort(key=lambda c: (c.time, c.call_id))
        for idx, c in enumerate(cloned, start=1):
            c.call_id = idx
            c.elevator_id = None
            c.pickup_time = None
            c.dropoff_time = None
        self._pending_queue = cloned
        self._pending_idx = 0
        self._next_call_id = len(cloned) + 1

    def _ensure_initialized(self) -> None:
        if not self._initialized:
            self.allocator.initialize(self.building)
            self._initialized = True

    def _assign_single_call(self, call: CallRequest) -> None:
        """Invoke the online allocator for one revealed call and apply the assignment."""
        t0 = time.perf_counter()
        elevator_id = self.allocator.allocate(call, self.building, self.current_time)
        self._wall_alloc_ms += (time.perf_counter() - t0) * 1000.0

        planned_route = self.allocator.get_planned_route(elevator_id)
        elevator = self.building.get_elevator(elevator_id)
        elevator.assign_call(call, planned_route=planned_route)
        self.metrics.record_allocation(call, self.current_time)

    def inject_call(self, src: int, target: int, weight_kg: Optional[float] = None) -> CallRequest:
        """Inject a live ad-hoc online call at `current_time` (e.g. from interactive GUI)."""
        self._ensure_initialized()
        if not self.building.is_valid_floor(src) or not self.building.is_valid_floor(target):
            raise ValueError(
                f"Floors ({src} -> {target}) out of building bounds "
                f"[{self.building.min_floor}, {self.building.max_floor}]"
            )
        if src == target:
            raise ValueError("Source and target floors must differ")

        w = (
            weight_kg
            if weight_kg is not None
            else round(
                max(
                    40.0,
                    min(
                        135.0,
                        self._rng.gauss(
                            self.config.sensors.avg_passenger_weight_kg,
                            self.config.sensors.passenger_weight_std_kg,
                        ),
                    ),
                ),
                1,
            )
        )
        call = CallRequest(
            call_id=self._next_call_id,
            time=round(self.current_time, 3),
            src=src,
            target=target,
            weight_kg=w,
        )
        self._validate_call(call)
        self._next_call_id += 1
        self._assign_single_call(call)
        return call

    @property
    def has_remaining_work(self) -> bool:
        """Return True if there are unrevealed calls, waiting passengers, or onboard riders."""
        if self._pending_idx < len(self._pending_queue):
            return True
        for elev in self.building.elevators:
            if elev.assigned_waiting or elev.onboard:
                return True
        return False

    def step(self) -> bool:
        """Advance the simulation by one time step `dt`.

        Returns:
            True if work remains after this step, False when all loaded calls are completed.
        """
        self._ensure_initialized()

        # 1. Reveal and allocate all online calls arriving up to current_time
        while (
            self._pending_idx < len(self._pending_queue)
            and self._pending_queue[self._pending_idx].time <= self.current_time + 1e-9
        ):
            call = self._pending_queue[self._pending_idx]
            self._pending_idx += 1
            self._assign_single_call(call)

        # 2. Step physical kinematics, FSM, and sensors for every elevator
        for elev in self.building.elevators:
            stops, completed = elev.step(
                now=self.current_time,
                dt=self.dt,
                rng=self._rng,
                sensor_cfg=self.config.sensors,
            )
            for stop_evt in stops:
                self.metrics.record_stop(stop_evt, elev)
            for done_call in completed:
                self.metrics.record_completion(done_call)

        # 3. Periodic allocator hook (e.g., adaptive idle parking)
        self.allocator.on_step(self.building, self.current_time)

        # 4. Advance simulation clock
        self.current_time = round(self.current_time + self.dt, 6)
        return self.has_remaining_work

    def run(self, max_extra_time: float = 900.0) -> SimulationResult:
        """Execute the full simulation until all loaded calls are served."""
        self._ensure_initialized()
        last_call_time = self._pending_queue[-1].time if self._pending_queue else 0.0
        hard_deadline = max(self.config.generator.duration_sec, last_call_time) + max_extra_time

        try:
            while self.has_remaining_work and self.current_time <= hard_deadline:
                self.step()
        finally:
            self.allocator.close()

        summary = self.metrics.summary(
            building=self.building,
            sim_duration_sec=self.current_time,
            wall_compute_ms=self._wall_alloc_ms,
        )
        return SimulationResult(
            metrics=summary,
            allocated_calls=list(self.metrics.allocated_calls),
            stop_events=list(self.metrics.stop_events),
            trace_rows=list(self.metrics.trace_rows),
        )

    def get_state_snapshot(self) -> dict:
        """Produce a complete real-time JSON state snapshot for the web GUI."""
        summary = self.metrics.summary(
            building=self.building,
            sim_duration_sec=self.current_time,
            wall_compute_ms=self._wall_alloc_ms,
        )

        # Aggregate floor waiting queues across elevators for lobby rendering
        floor_waiting: dict[str, list[dict]] = {}
        for elev in self.building.elevators:
            for c in elev.assigned_waiting:
                key = str(c.src)
                floor_waiting.setdefault(key, []).append(
                    {
                        "call_id": c.call_id,
                        "src": c.src,
                        "target": c.target,
                        "elevator_id": c.elevator_id,
                        "wait_sec": round(max(0.0, self.current_time - c.time), 1),
                    }
                )

        return {
            "time": round(self.current_time, 2),
            "scenario_name": self.config.scenario_name,
            "allocator_name": self.allocator.name,
            "allocator_telemetry": self.allocator.get_telemetry(),
            "traffic_mode": self.allocator.get_detected_traffic_mode(),
            "pending_unrevealed": len(self._pending_queue) - self._pending_idx,
            "has_remaining_work": self.has_remaining_work,
            "building": self.building.to_snapshot(),
            "floor_waiting": floor_waiting,
            "metrics": summary.to_dict(),
        }
