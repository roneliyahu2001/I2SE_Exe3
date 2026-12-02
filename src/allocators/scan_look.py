"""Baseline 2: Direction-aware SCAN / LOOK elevator allocator."""

from __future__ import annotations

from src.allocators.base import Allocator
from src.core.building import Building
from src.core.elevator import Elevator
from src.core.models import CallRequest, Direction, ElevatorState


class ScanLookAllocator(Allocator):
    """Direction-aware LOOK/SCAN elevator dispatcher.

    Estimates pickup arrival time using classic elevator sweep geometry:
    - Elevators already moving toward `src` in the matching call direction are preferred.
    - Elevators moving opposite or already past `src` incur the cost of completing
      their current directional sweep before reversing.
    """

    name: str = "ScanLook"

    def _estimate_pickup_eta(self, elev: Elevator, call: CallRequest) -> float:
        cur = elev.current_floor
        cfg = elev.config
        stop_dwell = cfg.open_time + cfg.close_time + cfg.start_time + cfg.stop_time

        if elev.state == ElevatorState.IDLE and not elev.route_stops:
            return elev.estimate_travel_time(cur, call.src, already_moving=False)

        base_delay = elev.remaining_door_time()
        stops = elev.route_stops
        call_dir = call.direction

        # Case 1: Moving UP and pickup is ahead and call also goes UP
        if elev.direction == Direction.UP and call.src >= cur - 0.1 and call_dir == Direction.UP:
            intermediate = sum(1 for f in set(stops) if cur < f < call.src)
            travel = elev.estimate_travel_time(cur, call.src, already_moving=True)
            return base_delay + travel + intermediate * stop_dwell

        # Case 2: Moving DOWN and pickup is ahead and call also goes DOWN
        if elev.direction == Direction.DOWN and call.src <= cur + 0.1 and call_dir == Direction.DOWN:
            intermediate = sum(1 for f in set(stops) if call.src < f < cur)
            travel = elev.estimate_travel_time(cur, call.src, already_moving=True)
            return base_delay + travel + intermediate * stop_dwell

        # Case 3: Must complete current directional sweep before reversing toward src
        if elev.direction == Direction.UP:
            peak = max(stops) if stops else cur
            sweep_dist = max(0.0, peak - cur) + abs(peak - call.src)
            num_stops = len(set(stops))
        elif elev.direction == Direction.DOWN:
            trough = min(stops) if stops else cur
            sweep_dist = max(0.0, cur - trough) + abs(call.src - trough)
            num_stops = len(set(stops))
        else:
            sweep_dist = abs(call.src - cur)
            num_stops = len(set(stops))

        return base_delay + (sweep_dist / cfg.speed) + num_stops * stop_dwell

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        eligible = building.eligible_elevators(call.src, call.target)
        if not eligible:
            raise ValueError(
                f"No elevator in building can serve call {call.src} -> {call.target}"
            )

        best_id = eligible[0].id
        best_cost = float("inf")

        for elev in eligible:
            eta = self._estimate_pickup_eta(elev, call)
            projected_load = len(elev.onboard) + len(elev.assigned_waiting) + 1
            load_penalty = 0.0
            if projected_load > elev.config.capacity_passengers:
                load_penalty = 60.0 * (projected_load - elev.config.capacity_passengers)
            else:
                load_penalty = (projected_load / elev.config.capacity_passengers) * 6.0

            cost = eta + load_penalty
            if cost < best_cost:
                best_cost = cost
                best_id = elev.id

        return best_id
