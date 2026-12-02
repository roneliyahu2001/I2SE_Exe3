"""Classic Baseline 0: First-Come, First-Served (FCFS / Dedicated-Trip) elevator allocator."""

from __future__ import annotations

from typing import Optional

from src.allocators.base import Allocator
from src.core.building import Building
from src.core.elevator import Elevator
from src.core.models import CallRequest, ElevatorState


class FCFSAllocator(Allocator):
    """First-Come, First-Served (Earliest Available Elevator, No Ride-Sharing) baseline.

    Selects the eligible elevator with the earliest estimated completion time of its
    existing FIFO stop queue and appends `[call.src, call.target]` strictly at the tail
    of that elevator's route (dedicated sequential trips without mid-route ride-sharing).
    """

    name: str = "FCFS"

    def __init__(self) -> None:
        self._last_planned_routes: dict[int, list[int]] = {}

    def initialize(self, building: Building) -> None:
        self._last_planned_routes.clear()

    def get_planned_route(self, elevator_id: int) -> Optional[list[int]]:
        return self._last_planned_routes.get(elevator_id)

    def _estimate_free_time(self, elev: Elevator, call: CallRequest, current_time: float) -> float:
        """Estimate when `elev` finishes all currently queued stops and reaches `call.src`."""
        cfg = elev.config
        t = current_time + elev.remaining_door_time()
        pos = elev.current_floor
        moving = elev.state == ElevatorState.MOVING

        for idx, stop in enumerate(elev.route_stops):
            t += elev.estimate_travel_time(pos, stop, already_moving=(idx == 0 and moving))
            t += cfg.open_time + elev.door_open_dwell_time + cfg.close_time
            pos = float(stop)
            moving = False

        # Add travel time from final queued stop to new call pickup floor
        t += elev.estimate_travel_time(pos, call.src, already_moving=False)
        return t

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        eligible = building.eligible_elevators(call.src, call.target)
        if not eligible:
            raise ValueError(
                f"No elevator in building can serve call {call.src} -> {call.target}"
            )

        best_elev = eligible[0]
        best_eta = float("inf")
        for elev in eligible:
            eta = self._estimate_free_time(elev, call, current_time)
            if eta < best_eta:
                best_eta = eta
                best_elev = elev

        # Strictly append pickup -> dropoff at tail (pure FCFS dedicated trips)
        tail_route = list(best_elev.route_stops)
        if not tail_route or tail_route[-1] != call.src:
            tail_route.append(call.src)
        if tail_route[-1] != call.target:
            tail_route.append(call.target)

        self._last_planned_routes[best_elev.id] = tail_route
        return best_elev.id
