"""Primary Algorithm: Online Marginal Total-Journey-Time Insertion with Destination Grouping (DD-MCT)."""

from __future__ import annotations

from collections import deque
from typing import Optional

from src.allocators.base import Allocator
from src.core.building import Building
from src.core.elevator import Elevator
from src.core.models import CallRequest, Direction, ElevatorState


class SmartDestinationDispatchAllocator(Allocator):
    """Online Marginal Cost & Destination-Grouping Allocator (DD-MCT).

    Algorithm Summary:
      1. For every eligible elevator, computes the exact kinematic baseline cost
         of all currently onboard and assigned-waiting passengers along its active route.
      2. Generates direction-coherent candidate routes inserting `(call.src, call.target)`
         with pickup strictly preceding dropoff (reusing existing stops whenever possible).
      3. Evaluates exact marginal cost Delta-C = C(new_route) - C(old_route), combining:
           - Exact kinematic ETA simulation (start, cruise, stop, door open/close)
           - Weighted wait-time + total-journey-time objective
           - Hard capacity/weight flow simulation along the route
           - Destination clustering bonus (rewarding shared/adjacent destinations & origins)
           - Anti-starvation quadratic aging penalty for long waits
           - Dynamic traffic-mode sectoring (up-peak / down-peak / mixed)
      4. Periodically repositions idle elevators (`on_step`) based on the detected
         rolling-window traffic regime.
    """

    name: str = "SmartDD-MCT"

    def __init__(
        self,
        wait_weight: float = 0.65,
        journey_weight: float = 1.0,
        stop_penalty: float = 1.8,
        grouping_bonus: float = 4.5,
        near_grouping_bonus: float = 1.6,
        aging_threshold_sec: float = 25.0,
        aging_weight: float = 0.08,
        idle_park_delay_sec: float = 4.0,
        enable_idle_parking: bool = True,
    ) -> None:
        self.wait_weight = wait_weight
        self.journey_weight = journey_weight
        self.stop_penalty = stop_penalty
        self.grouping_bonus = grouping_bonus
        self.near_grouping_bonus = near_grouping_bonus
        self.aging_threshold_sec = aging_threshold_sec
        self.aging_weight = aging_weight
        self.idle_park_delay_sec = idle_park_delay_sec
        self.enable_idle_parking = enable_idle_parking

        self._recent_calls: deque[tuple[float, int, int]] = deque()
        self._traffic_mode: str = "mixed"
        self._last_planned_routes: dict[int, list[int]] = {}
        self._last_park_check: float = -10.0

    def initialize(self, building: Building) -> None:
        self._recent_calls.clear()
        self._traffic_mode = "mixed"
        self._last_planned_routes.clear()
        self._last_park_check = -10.0

    def get_planned_route(self, elevator_id: int) -> Optional[list[int]]:
        return self._last_planned_routes.get(elevator_id)

    def get_detected_traffic_mode(self) -> str:
        return self._traffic_mode

    def detect_traffic_mode(self, building: Building, current_time: float) -> str:
        """Classify active traffic regime over a 90-second rolling window."""
        window_sec = 90.0
        while self._recent_calls and (current_time - self._recent_calls[0][0]) > window_sec:
            self._recent_calls.popleft()

        total = len(self._recent_calls)
        if total < 5:
            return self._traffic_mode

        lobby = building.lobby_floor
        up_from_lobby = sum(
            1 for _, s, d in self._recent_calls if s <= lobby and d > lobby
        )
        down_to_lobby = sum(
            1 for _, s, d in self._recent_calls if s > lobby and d <= lobby
        )

        if up_from_lobby / total >= 0.58:
            self._traffic_mode = "up_peak"
        elif down_to_lobby / total >= 0.58:
            self._traffic_mode = "down_peak"
        else:
            self._traffic_mode = "mixed"
        return self._traffic_mode

    def _simulate_route_cost(
        self,
        elev: Elevator,
        route: list[int],
        onboard: list[CallRequest],
        waiting: list[CallRequest],
        current_time: float,
    ) -> float:
        """Simulate exact kinematics & capacity flow along `route` and return total objective cost."""
        cfg = elev.config
        t = current_time + elev.remaining_door_time()
        pos = elev.current_floor
        already_moving = elev.state == ElevatorState.MOVING

        # Track active onboard and waiting lists by lightweight tuples for speed
        active_onboard: list[tuple[int, float]] = [(p.target, p.weight_kg) for p in onboard]
        pending_waiting: list[tuple[int, int, float, float]] = [
            (c.src, c.target, c.time, c.weight_kg) for c in waiting
        ]
        # Track passenger timing costs
        total_cost = 0.0
        overload_events = 0
        stops_executed = 0

        # Track pickup time for waiting passengers once they board
        onboard_with_meta: list[tuple[int, float, float, bool]] = [
            # (target, weight_kg, call_time, is_already_onboard)
            (p.target, p.weight_kg, p.time, True)
            for p in onboard
        ]

        for idx, floor in enumerate(route):
            dist = abs(floor - pos)
            if dist > 1e-6:
                moving_same_dir = False
                if idx == 0 and already_moving:
                    if elev.direction == Direction.UP and floor > pos:
                        moving_same_dir = True
                    elif elev.direction == Direction.DOWN and floor < pos:
                        moving_same_dir = True
                start_cost = 0.0 if moving_same_dir else cfg.start_time
                t += start_cost + (dist / cfg.speed) + cfg.stop_time
                pos = float(floor)
                already_moving = False

            # Door opening
            t += cfg.open_time
            stops_executed += 1

            # 1. Alight passengers whose target == floor
            remaining_onboard: list[tuple[int, float, float, bool]] = []
            for target_f, weight, call_t, was_onboard in onboard_with_meta:
                if target_f == floor:
                    journey = max(0.0, t - call_t)
                    total_cost += self.journey_weight * journey
                else:
                    remaining_onboard.append((target_f, weight, call_t, was_onboard))
            onboard_with_meta = remaining_onboard

            # 2. Board waiting passengers whose src == floor respecting capacity & weight
            cur_weight = sum(item[1] for item in onboard_with_meta)
            still_waiting: list[tuple[int, int, float, float]] = []
            for src_f, target_f, call_t, weight in pending_waiting:
                if src_f == floor:
                    if (
                        len(onboard_with_meta) + 1 <= cfg.capacity_passengers
                        and cur_weight + weight <= cfg.max_weight_kg + 1e-6
                    ):
                        wait = max(0.0, t - call_t)
                        total_cost += self.wait_weight * wait
                        if wait > self.aging_threshold_sec:
                            excess = wait - self.aging_threshold_sec
                            total_cost += self.aging_weight * (excess * excess)
                        onboard_with_meta.append((target_f, weight, call_t, False))
                        cur_weight += weight
                    else:
                        overload_events += 1
                        still_waiting.append((src_f, target_f, call_t, weight))
                else:
                    still_waiting.append((src_f, target_f, call_t, weight))
            pending_waiting = still_waiting

            # Door closing before moving to next stop
            if idx < len(route) - 1:
                t += cfg.close_time

        # Penalize any unserved passenger (e.g. from capacity overflow or invalid insertion)
        unserved = len(onboard_with_meta) + len(pending_waiting)
        if unserved > 0 or overload_events > 0:
            total_cost += 180.0 * (unserved + overload_events)

        total_cost += self.stop_penalty * stops_executed
        return total_cost

    def _generate_candidate_routes(
        self,
        elev: Elevator,
        call: CallRequest,
    ) -> list[list[int]]:
        """Generate valid, deduplicated insertion candidates placing src before target."""
        base = list(elev.route_stops)
        n = len(base)
        candidates: list[list[int]] = []
        seen: set[tuple[int, ...]] = set()

        # Respect mid-flight commitment: do not prepend a stop behind the moving cabin
        min_insert_idx = 0
        if elev.state == ElevatorState.MOVING and base:
            if elev.direction == Direction.UP and call.src <= elev.current_floor + 0.15:
                min_insert_idx = 1
            elif elev.direction == Direction.DOWN and call.src >= elev.current_floor - 0.15:
                min_insert_idx = 1

        # Cap brute-force insertion search if route is unusually long
        max_n = min(n, 10)
        for i in range(min_insert_idx, max_n + 1):
            # Reuse existing stop if base[i] == call.src or base[i-1] == call.src
            if i < n and base[i] == call.src:
                with_src = base
                src_pos = i
            elif i > 0 and base[i - 1] == call.src:
                with_src = base
                src_pos = i - 1
            else:
                with_src = base[:i] + [call.src] + base[i:]
                src_pos = i

            m = len(with_src)
            for j in range(src_pos + 1, min(m, src_pos + 10) + 1):
                if j < m and with_src[j] == call.target:
                    cand = with_src
                elif j > 0 and with_src[j - 1] == call.target:
                    cand = with_src
                else:
                    cand = with_src[:j] + [call.target] + with_src[j:]

                key = tuple(cand)
                if key not in seen:
                    seen.add(key)
                    candidates.append(cand)

        # Always include appending at the tail as guaranteed fallback
        tail = list(base)
        if not tail or tail[-1] != call.src:
            tail.append(call.src)
        if tail[-1] != call.target:
            tail.append(call.target)
        tkey = tuple(tail)
        if tkey not in seen:
            candidates.append(tail)

        return candidates

    def _destination_grouping_adjustment(
        self,
        elev: Elevator,
        call: CallRequest,
        building: Building,
        eligible_count: int,
        elev_rank_idx: int,
    ) -> float:
        """Compute clustering bonus (negative = better) and up-peak sector affinity."""
        adjustment = 0.0
        existing_targets = {p.target for p in elev.onboard} | {
            c.target for c in elev.assigned_waiting
        }
        existing_srcs = {c.src for c in elev.assigned_waiting}

        # Strong reward for exact destination match (eliminates an entire stop!)
        if call.target in existing_targets:
            adjustment -= self.grouping_bonus
        elif any(abs(call.target - t) == 1 for t in existing_targets):
            adjustment -= self.near_grouping_bonus

        # Reward shared pickup floor when traveling in the same direction
        if call.src in existing_srcs:
            same_dir = any(
                c.src == call.src and c.direction == call.direction
                for c in elev.assigned_waiting
            )
            if same_dir:
                adjustment -= self.near_grouping_bonus

        # Dynamic Up-Peak Sector Affinity: gently partition upper floors across cars
        # when cars are loading at the lobby so each cabin serves a tight floor band.
        if (
            self._traffic_mode == "up_peak"
            and call.src == building.lobby_floor
            and call.target > building.lobby_floor
            and eligible_count >= 2
        ):
            span = max(1, building.max_floor - building.lobby_floor)
            sector_width = span / eligible_count
            ideal_sector = min(
                eligible_count - 1,
                int((call.target - building.lobby_floor - 1) / max(sector_width, 1e-6)),
            )
            sector_dist = abs(elev_rank_idx - ideal_sector)
            adjustment += sector_dist * 1.4

        return adjustment

    def evaluate_insertion(
        self,
        elev: Elevator,
        call: CallRequest,
        building: Building,
        current_time: float,
        eligible_count: int,
        elev_rank_idx: int,
    ) -> tuple[float, list[int]]:
        """Evaluate exact marginal cost Delta-C and best route for inserting `call` into `elev`."""
        base_cost = self._simulate_route_cost(
            elev=elev,
            route=list(elev.route_stops),
            onboard=elev.onboard,
            waiting=elev.assigned_waiting,
            current_time=current_time,
        )

        candidates = self._generate_candidate_routes(elev, call)
        combined_waiting = list(elev.assigned_waiting) + [call]

        best_marginal = float("inf")
        best_route = candidates[0]

        for cand_route in candidates:
            new_cost = self._simulate_route_cost(
                elev=elev,
                route=cand_route,
                onboard=elev.onboard,
                waiting=combined_waiting,
                current_time=current_time,
            )
            marginal = new_cost - base_cost
            if marginal < best_marginal:
                best_marginal = marginal
                best_route = cand_route

        grouping_adj = self._destination_grouping_adjustment(
            elev=elev,
            call=call,
            building=building,
            eligible_count=eligible_count,
            elev_rank_idx=elev_rank_idx,
        )
        return best_marginal + grouping_adj, best_route

    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        """Choose the elevator minimizing online marginal total journey cost (DD-MCT)."""
        self._recent_calls.append((current_time, call.src, call.target))
        self.detect_traffic_mode(building, current_time)

        eligible = building.eligible_elevators(call.src, call.target)
        if not eligible:
            raise ValueError(
                f"No elevator in building can serve call {call.src} -> {call.target}"
            )

        best_id = eligible[0].id
        best_cost = float("inf")
        best_route: list[int] = []

        n_elig = len(eligible)
        for rank_idx, elev in enumerate(eligible):
            marginal_cost, candidate_route = self.evaluate_insertion(
                elev=elev,
                call=call,
                building=building,
                current_time=current_time,
                eligible_count=n_elig,
                elev_rank_idx=rank_idx,
            )
            if marginal_cost < best_cost:
                best_cost = marginal_cost
                best_id = elev.id
                best_route = candidate_route

        self._last_planned_routes[best_id] = best_route
        return best_id

    def on_step(self, building: Building, current_time: float) -> None:
        """Apply adaptive traffic-aware idle parking without causing unnecessary thrashing."""
        if not self.enable_idle_parking:
            return
        if current_time - self._last_park_check < 3.0:
            return
        self._last_park_check = current_time

        mode = self.detect_traffic_mode(building, current_time)
        idle_elevators = [
            e
            for e in building.elevators
            if e.state == ElevatorState.IDLE
            and not e.route_stops
            and not e.onboard
            and not e.assigned_waiting
            and (current_time - e.idle_since) >= self.idle_park_delay_sec
        ]
        if not idle_elevators:
            return

        lobby = building.lobby_floor
        max_f = building.max_floor
        span = max(1, max_f - lobby)

        if mode == "up_peak":
            # Send idle elevators promptly back to lobby to eliminate morning wait times
            for elev in idle_elevators:
                if elev.config.min_floor <= lobby <= elev.config.max_floor:
                    if abs(elev.current_floor - lobby) >= 1.0:
                        elev.set_parking_target(lobby)
        elif mode == "down_peak":
            # Distribute idle elevators across upper office floors to catch evening departures
            n = len(building.elevators)
            for idx, elev in enumerate(idle_elevators):
                frac = (idx + 1) / (len(idle_elevators) + 1)
                target_f = int(round(lobby + max(2.0, span * (0.35 + 0.6 * frac))))
                target_f = max(elev.config.min_floor, min(elev.config.max_floor, target_f))
                if abs(elev.current_floor - target_f) >= 2.0 and n >= 1:
                    elev.set_parking_target(target_f)
        else:
            # Mixed traffic: keep one idle car near lobby, spread others across mid/upper floors
            lobby_covered = any(
                abs(e.current_floor - lobby) <= 1.0
                for e in building.elevators
                if e.state == ElevatorState.IDLE
            )
            for idx, elev in enumerate(idle_elevators):
                if not lobby_covered and elev.config.min_floor <= lobby <= elev.config.max_floor:
                    elev.set_parking_target(lobby)
                    lobby_covered = True
                else:
                    frac = (idx + 1) / (len(idle_elevators) + 1)
                    target_f = int(round(lobby + span * frac))
                    target_f = max(elev.config.min_floor, min(elev.config.max_floor, target_f))
                    if abs(elev.current_floor - target_f) >= 3.0:
                        elev.set_parking_target(target_f)
