"""Baseline 1: Nearest-Car heuristic elevator allocator."""

from __future__ import annotations

from src.allocators.base import Allocator
from src.core.building import Building
from src.core.models import CallRequest, Direction


class NearestCarAllocator(Allocator):
    """Simple distance-and-load baseline allocator.

    Selects the eligible elevator with the smallest combination of travel distance
    to the pickup floor, active queue length, and cabin load ratio. Does not
    perform destination grouping or marginal journey-time optimization.
    """

    name: str = "NearestCar"

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        eligible = building.eligible_elevators(call.src, call.target)
        if not eligible:
            raise ValueError(
                f"No elevator in building can serve call {call.src} -> {call.target}"
            )

        best_id = eligible[0].id
        best_score = float("inf")

        for elev in eligible:
            dist = abs(elev.current_floor - call.src)
            travel_est = dist / elev.config.speed
            queue_penalty = len(elev.route_stops) * 2.5
            load_penalty = elev.load_ratio * 10.0

            # Penalize elevators currently moving away from the pickup floor
            dir_penalty = 0.0
            if elev.direction == Direction.UP and call.src < elev.current_floor:
                dir_penalty = 6.0
            elif elev.direction == Direction.DOWN and call.src > elev.current_floor:
                dir_penalty = 6.0

            # Avoid assigning to a full cabin if alternatives exist
            capacity_penalty = (
                40.0
                if (
                    len(elev.onboard) + len(elev.assigned_waiting)
                    >= elev.config.capacity_passengers
                )
                else 0.0
            )

            score = travel_est + queue_penalty + load_penalty + dir_penalty + capacity_penalty
            if score < best_score:
                best_score = score
                best_id = elev.id

        return best_id
