"""Observer-pattern metrics collector for simulation KPIs and sensor telemetry traces."""

from __future__ import annotations

import statistics
from typing import Protocol

from src.core.building import Building
from src.core.elevator import Elevator
from src.core.models import CallRequest, SimulationMetrics, StopEvent


class SimulationObserver(Protocol):
    """Observer protocol notified on key simulation lifecycle events."""

    def record_allocation(self, call: CallRequest, now: float) -> None: ...
    def record_stop(self, event: StopEvent, elevator: Elevator) -> None: ...
    def record_completion(self, call: CallRequest) -> None: ...


def _percentile(sorted_values: list[float], pct: float) -> float:
    """Compute linear-interpolated percentile from a pre-sorted list."""
    if not sorted_values:
        return 0.0
    if len(sorted_values) == 1:
        return sorted_values[0]
    k = (len(sorted_values) - 1) * (pct / 100.0)
    f = int(k)
    c = min(f + 1, len(sorted_values) - 1)
    if f == c:
        return sorted_values[f]
    return sorted_values[f] + (sorted_values[c] - sorted_values[f]) * (k - f)


class MetricsCollector:
    """Collects online allocations, stop events, passenger completions, and forensic telemetry."""

    def __init__(self, scenario_name: str, allocator_name: str) -> None:
        self.scenario_name = scenario_name
        self.allocator_name = allocator_name
        self.allocated_calls: list[CallRequest] = []
        self.completed_calls: list[CallRequest] = []
        self.stop_events: list[StopEvent] = []
        self.trace_rows: list[dict] = []

    def record_allocation(self, call: CallRequest, now: float) -> None:
        self.allocated_calls.append(call)
        self.trace_rows.append(
            {
                "time": round(now, 3),
                "event_type": "ALLOCATE",
                "elevator_id": call.elevator_id,
                "floor": call.src,
                "target_floor": call.target,
                "call_id": call.call_id,
                "onboard_count": "",
                "weight_kg": round(call.weight_kg, 1),
                "wait_time": "",
                "journey_time": "",
                "door_obstructed": False,
                "vibration_g": "",
            }
        )

    def record_stop(self, event: StopEvent, elevator: Elevator) -> None:
        self.stop_events.append(event)
        self.trace_rows.append(
            {
                "time": round(event.time, 3),
                "event_type": "STOP",
                "elevator_id": event.elevator_id,
                "floor": event.floor,
                "target_floor": "",
                "call_id": "",
                "onboard_count": event.onboard_after,
                "weight_kg": round(event.weight_after_kg, 1),
                "wait_time": "",
                "journey_time": "",
                "door_obstructed": event.door_obstructed,
                "vibration_g": round(elevator.sensors.vibration_g, 3),
            }
        )

    def record_completion(self, call: CallRequest) -> None:
        self.completed_calls.append(call)
        self.trace_rows.append(
            {
                "time": round(call.dropoff_time or 0.0, 3),
                "event_type": "COMPLETE",
                "elevator_id": call.elevator_id,
                "floor": call.target,
                "target_floor": call.target,
                "call_id": call.call_id,
                "onboard_count": "",
                "weight_kg": round(call.weight_kg, 1),
                "wait_time": round(call.wait_time or 0.0, 3),
                "journey_time": round(call.journey_time or 0.0, 3),
                "door_obstructed": False,
                "vibration_g": "",
            }
        )

    def summary(
        self,
        building: Building,
        sim_duration_sec: float,
        wall_compute_ms: float = 0.0,
    ) -> SimulationMetrics:
        """Compute full KPI summary across all completed requests and elevator telemetry."""
        waits = sorted(
            c.wait_time for c in self.completed_calls if c.wait_time is not None
        )
        rides = [
            c.ride_time for c in self.completed_calls if c.ride_time is not None
        ]
        journeys = sorted(
            c.journey_time for c in self.completed_calls if c.journey_time is not None
        )

        avg_wait = statistics.fmean(waits) if waits else 0.0
        med_wait = statistics.median(waits) if waits else 0.0
        p95_wait = _percentile(waits, 95.0)
        max_wait = waits[-1] if waits else 0.0

        avg_ride = statistics.fmean(rides) if rides else 0.0
        avg_journey = statistics.fmean(journeys) if journeys else 0.0
        p95_journey = _percentile(journeys, 95.0)

        total_floors = sum(e.total_floors_traveled for e in building.elevators)
        door_obs = sum(e.door_obstruction_count for e in building.elevators)

        return SimulationMetrics(
            scenario_name=self.scenario_name,
            allocator_name=self.allocator_name,
            total_requests=len(self.allocated_calls),
            completed_requests=len(self.completed_calls),
            avg_wait_time=avg_wait,
            median_wait_time=med_wait,
            p95_wait_time=p95_wait,
            max_wait_time=max_wait,
            avg_ride_time=avg_ride,
            avg_journey_time=avg_journey,
            p95_journey_time=p95_journey,
            total_stops=len(self.stop_events),
            total_floors_traveled=total_floors,
            door_obstructions=door_obs,
            sim_duration_sec=sim_duration_sec,
            wall_compute_ms=wall_compute_ms,
            wait_times=waits,
            journey_times=journeys,
        )
