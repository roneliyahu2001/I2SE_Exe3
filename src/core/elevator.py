"""Elevator physics, finite state machine, route execution, and cabin sensors."""

from __future__ import annotations

import random
from typing import Optional

from src.core.config import ElevatorConfig, SensorConfig
from src.core.models import CallRequest, Direction, ElevatorState, SensorReadings, StopEvent


class Elevator:
    """Simulates a single smart elevator with kinematics, FSM, load limits, and sensors.

    State Machine:
        IDLE -> MOVING -> DOOR_OPENING -> DOOR_OPEN -> DOOR_CLOSING -> (MOVING | IDLE)
        IDLE -> DOOR_OPENING (when assigned a call at the cabin's current floor)
    """

    def __init__(self, config: ElevatorConfig, door_open_dwell_time: float = 0.2) -> None:
        self.config: ElevatorConfig = config
        self.door_open_dwell_time: float = max(0.0, door_open_dwell_time)
        self.current_floor: float = float(config.initial_floor)
        self.state: ElevatorState = ElevatorState.IDLE
        self.direction: Direction = Direction.IDLE

        # Ordered list of upcoming stop floors; route_stops[0] is active destination
        self.route_stops: list[int] = []
        self.assigned_waiting: list[CallRequest] = []
        self.onboard: list[CallRequest] = []

        # Internal kinematics / FSM phase timers
        self._start_remaining: float = 0.0
        self._stop_remaining: float = 0.0
        self._door_timer: float = 0.0
        self._active_target: Optional[int] = None
        self._parking_target: Optional[int] = None
        self._current_stop_obstructed: bool = False

        # Cumulative operational telemetry
        self.total_stops: int = 0
        self.total_floors_traveled: float = 0.0
        self.door_obstruction_count: int = 0
        self.idle_since: float = 0.0

        self.sensors: SensorReadings = SensorReadings(
            position_floor=self.current_floor,
            speed_fps=0.0,
            weight_kg=0.0,
            load_ratio=0.0,
            door_obstructed=False,
            vibration_g=0.02,
            door_open_fraction=0.0,
        )

    @property
    def id(self) -> int:
        """Unique elevator identifier."""
        return self.config.id

    @property
    def current_weight_kg(self) -> float:
        """Total mass of currently onboard passengers (kg)."""
        return sum(p.weight_kg for p in self.onboard)

    @property
    def passenger_count(self) -> int:
        """Number of currently onboard passengers."""
        return len(self.onboard)

    @property
    def load_ratio(self) -> float:
        """Max utilization ratio across passenger count and weight cell."""
        count_ratio = len(self.onboard) / self.config.capacity_passengers
        weight_ratio = self.current_weight_kg / self.config.max_weight_kg
        return max(count_ratio, weight_ratio)

    def can_serve(self, src: int, target: int) -> bool:
        """Return True if both source and target floors lie in this elevator's shaft range."""
        return (
            self.config.min_floor <= src <= self.config.max_floor
            and self.config.min_floor <= target <= self.config.max_floor
        )

    def can_board(self, call: CallRequest) -> bool:
        """Check strict passenger count and load-cell weight capacity limits."""
        if len(self.onboard) + 1 > self.config.capacity_passengers:
            return False
        if self.current_weight_kg + call.weight_kg > self.config.max_weight_kg + 1e-6:
            return False
        return True

    def estimate_travel_time(
        self,
        from_floor: float,
        to_floor: float,
        already_moving: bool = False,
    ) -> float:
        """Compute exact kinematic travel time between two floors."""
        distance = abs(to_floor - from_floor)
        if distance < 1e-6:
            return 0.0
        start_cost = 0.0 if already_moving else self.config.start_time
        return start_cost + (distance / self.config.speed) + self.config.stop_time

    def remaining_door_time(self) -> float:
        """Return estimated remaining seconds before cabin can depart its current door cycle."""
        if self.state == ElevatorState.DOOR_OPENING:
            return max(0.0, self._door_timer) + self.door_open_dwell_time + self.config.close_time
        if self.state == ElevatorState.DOOR_OPEN:
            return max(0.0, self._door_timer) + self.config.close_time
        if self.state == ElevatorState.DOOR_CLOSING:
            return max(0.0, self._door_timer)
        return 0.0

    def assign_call(self, call: CallRequest, planned_route: Optional[list[int]] = None) -> None:
        """Assign an incoming destination-dispatch call to this elevator.

        If `planned_route` is provided (e.g., from SmartDestinationDispatchAllocator),
        it is validated and applied directly; otherwise a direction-coherent LOOK route
        is constructed automatically.
        """
        if not self.can_serve(call.src, call.target):
            raise ValueError(
                f"Elevator {self.id} cannot serve call {call.src}->{call.target} "
                f"(range [{self.config.min_floor}, {self.config.max_floor}])"
            )

        call.elevator_id = self.id
        self.assigned_waiting.append(call)
        self._parking_target = None

        if planned_route is not None:
            cleaned = self._sanitize_route(planned_route)
            self.route_stops = cleaned
        else:
            self.route_stops = self._build_coherent_route()

        self._ensure_route_completeness()

    def set_parking_target(self, floor: int) -> None:
        """Reposition an idle elevator to a strategic parking floor (no door cycle)."""
        if self.state != ElevatorState.IDLE:
            return
        if self.assigned_waiting or self.onboard or self.route_stops:
            return
        if not (self.config.min_floor <= floor <= self.config.max_floor):
            return
        if abs(self.current_floor - floor) < 0.1:
            return
        self._parking_target = floor
        self.route_stops = [floor]

    def _sanitize_route(self, route: list[int]) -> list[int]:
        """Deduplicate consecutive identical stops and clamp within elevator shaft bounds."""
        sanitized: list[int] = []
        for f in route:
            if not (self.config.min_floor <= f <= self.config.max_floor):
                continue
            if not sanitized or sanitized[-1] != f:
                sanitized.append(f)
        return sanitized

    def _build_coherent_route(self) -> list[int]:
        """Build a direction-coherent SCAN/LOOK route serving all onboard & waiting calls.

        When the cabin cannot currently board a waiting passenger due to passenger-count or
        weight limits, onboard dropoffs are scheduled strictly before deferred pickups so
        the elevator never makes phantom stops at full capacity.
        """
        required_targets = {p.target for p in self.onboard}
        boardable_waiting = [c for c in self.assigned_waiting if self.can_board(c)]
        deferred_waiting = [c for c in self.assigned_waiting if not self.can_board(c)]

        waiting_srcs = {c.src for c in boardable_waiting}
        immediate_stops = required_targets | waiting_srcs
        if not immediate_stops and deferred_waiting:
            immediate_stops = {c.src for c in deferred_waiting}
        if not immediate_stops:
            return []

        cur = self.current_floor
        if self.direction == Direction.UP:
            primary_dir = Direction.UP
        elif self.direction == Direction.DOWN:
            primary_dir = Direction.DOWN
        else:
            nearest = min(immediate_stops, key=lambda f: abs(f - cur))
            primary_dir = Direction.UP if nearest >= cur else Direction.DOWN

        # Sweep in primary direction, then reverse sweep
        if primary_dir == Direction.UP:
            up_stops = sorted(f for f in immediate_stops if f >= cur - 1e-6)
            down_stops = sorted((f for f in immediate_stops if f < cur - 1e-6), reverse=True)
            route = up_stops + down_stops
        else:
            down_stops = sorted((f for f in immediate_stops if f <= cur + 1e-6), reverse=True)
            up_stops = sorted(f for f in immediate_stops if f > cur + 1e-6)
            route = down_stops + up_stops

        # Ensure every boardable waiting passenger's target appears strictly AFTER pickup
        for c in boardable_waiting:
            if c.src not in route:
                route.append(c.src)
            src_idx = route.index(c.src)
            if c.target not in route[src_idx + 1 :]:
                inserted = False
                for idx in range(src_idx + 1, len(route)):
                    prev_f = route[idx - 1]
                    curr_f = route[idx]
                    if (prev_f <= c.target <= curr_f) or (curr_f <= c.target <= prev_f):
                        route.insert(idx, c.target)
                        inserted = True
                        break
                if not inserted:
                    route.append(c.target)

        # Schedule deferred waiting pickups strictly AFTER onboard dropoffs free capacity
        for c in deferred_waiting:
            if not route or route[-1] != c.src:
                route.append(c.src)
            if route[-1] != c.target:
                route.append(c.target)

        return self._sanitize_route(route)

    def _ensure_route_completeness(self) -> None:
        """Guarantee every onboard target and every waiting pickup+dropoff is scheduled."""
        if not self.onboard and not self.assigned_waiting:
            return

        # Make sure all onboard targets are in route_stops
        for p in self.onboard:
            if p.target not in self.route_stops:
                self.route_stops.append(p.target)

        # Find first onboard dropoff index (if any) for deferring currently-unboardable calls
        first_dropoff_idx = -1
        if self.onboard:
            onboard_targets = {p.target for p in self.onboard}
            for idx, f in enumerate(self.route_stops):
                if f in onboard_targets:
                    first_dropoff_idx = idx
                    break

        # Make sure all waiting calls have src scheduled and target after src
        for c in self.assigned_waiting:
            if not self.can_board(c) and first_dropoff_idx >= 0:
                # Must visit src AFTER at least one onboard dropoff frees space
                after_drop = self.route_stops[first_dropoff_idx + 1 :]
                if c.src not in after_drop:
                    self.route_stops.append(c.src)
                src_idx = first_dropoff_idx + 1 + self.route_stops[first_dropoff_idx + 1 :].index(c.src)
            else:
                if c.src not in self.route_stops:
                    self.route_stops.append(c.src)
                src_idx = self.route_stops.index(c.src)

            if c.target not in self.route_stops[src_idx + 1 :]:
                self.route_stops.append(c.target)

        self.route_stops = self._sanitize_route(self.route_stops)

    def _has_service_at_floor(self, floor: int) -> bool:
        """Return True ONLY if someone alights here OR a waiting passenger can actually board.

        Prevents phantom door openings when a full/max-weight elevator passes a pickup floor
        with nobody disembarking to free capacity.
        """
        if any(p.target == floor for p in self.onboard):
            return True
        if any(c.src == floor and self.can_board(c) for c in self.assigned_waiting):
            return True
        return False

    def _start_moving_to(self, target_floor: int) -> None:
        """Initiate physical movement from standstill toward target_floor."""
        self._active_target = target_floor
        self.direction = Direction.UP if target_floor > self.current_floor else Direction.DOWN
        self.state = ElevatorState.MOVING
        self._start_remaining = self.config.start_time
        self._stop_remaining = self.config.stop_time

    def step(
        self,
        now: float,
        dt: float,
        rng: random.Random,
        sensor_cfg: SensorConfig,
    ) -> tuple[list[StopEvent], list[CallRequest]]:
        """Advance cabin physics and state machine by `dt` seconds.

        Returns:
            A tuple of `(stop_events, completed_calls)` emitted during this step.
        """
        stop_events: list[StopEvent] = []
        completed_calls: list[CallRequest] = []
        prev_floor = self.current_floor
        instant_speed = 0.0

        # Ensure no onboard or waiting passenger is ever left without a route
        if not self.route_stops and (self.onboard or self.assigned_waiting):
            self.route_stops = self._build_coherent_route()

        if self.state == ElevatorState.IDLE:
            while self.route_stops:
                next_floor = self.route_stops[0]
                if abs(self.current_floor - next_floor) < 1e-6:
                    self.current_floor = float(next_floor)
                    self.route_stops.pop(0)
                    if self._has_service_at_floor(next_floor):
                        self.state = ElevatorState.DOOR_OPENING
                        self._door_timer = self.config.open_time
                        self._active_target = next_floor
                        self._current_stop_obstructed = False
                        break
                    else:
                        # Skip non-service stop (e.g., full cabin or completed parking)
                        self._parking_target = None
                        continue
                else:
                    self._start_moving_to(next_floor)
                    break
            if self.state == ElevatorState.IDLE and not self.route_stops:
                self.direction = Direction.IDLE

        elif self.state == ElevatorState.MOVING:
            # Allow seamless mid-flight target update ONLY if new stop lies strictly ahead
            # in the current travel direction (so we never violently reverse mid-shaft).
            if self.route_stops:
                candidate = self.route_stops[0]
                if self._active_target is None:
                    self._active_target = candidate
                    self._stop_remaining = self.config.stop_time
                elif candidate != self._active_target:
                    if self.direction == Direction.UP and candidate > self.current_floor + 0.05:
                        self._active_target = candidate
                        if self._stop_remaining < self.config.stop_time:
                            self._stop_remaining = self.config.stop_time
                    elif self.direction == Direction.DOWN and candidate < self.current_floor - 0.05:
                        self._active_target = candidate
                        if self._stop_remaining < self.config.stop_time:
                            self._stop_remaining = self.config.stop_time

            target = self._active_target
            if target is None:
                self.state = ElevatorState.IDLE
                self.direction = Direction.IDLE
            else:
                remaining_dt = dt
                # Phase 1: Acceleration / start overhead
                if self._start_remaining > 0.0:
                    used = min(remaining_dt, self._start_remaining)
                    self._start_remaining -= used
                    remaining_dt -= used
                    accel_frac = 1.0 - (self._start_remaining / max(self.config.start_time, 1e-6))
                    instant_speed = float(self.direction) * self.config.speed * accel_frac

                # Phase 2: Constant-speed cruise
                if remaining_dt > 0.0 and abs(target - self.current_floor) > 1e-6:
                    dist = abs(target - self.current_floor)
                    max_move = self.config.speed * remaining_dt
                    if dist <= max_move:
                        time_used = dist / self.config.speed
                        self.current_floor = float(target)
                        remaining_dt -= time_used
                        instant_speed = float(self.direction) * self.config.speed
                    else:
                        step_dir = 1.0 if target > self.current_floor else -1.0
                        self.current_floor += step_dir * max_move
                        remaining_dt = 0.0
                        instant_speed = step_dir * self.config.speed

                # Phase 3: Deceleration / floor leveling
                if abs(target - self.current_floor) <= 1e-6 and remaining_dt >= 0.0:
                    self.current_floor = float(target)
                    if self._stop_remaining > 0.0:
                        used = min(remaining_dt, self._stop_remaining)
                        self._stop_remaining -= used
                        remaining_dt -= used
                        decel_frac = self._stop_remaining / max(self.config.stop_time, 1e-6)
                        instant_speed = float(self.direction) * self.config.speed * decel_frac

                    if self._stop_remaining <= 1e-9:
                        arrived_floor = int(round(self.current_floor))
                        self.current_floor = float(arrived_floor)
                        if self.route_stops and self.route_stops[0] == arrived_floor:
                            self.route_stops.pop(0)
                        elif arrived_floor in self.route_stops and self._has_service_at_floor(arrived_floor):
                            self.route_stops.remove(arrived_floor)

                        if self._has_service_at_floor(arrived_floor):
                            self.state = ElevatorState.DOOR_OPENING
                            self._door_timer = self.config.open_time
                            self._current_stop_obstructed = False
                            instant_speed = 0.0
                        else:
                            # Parking move or full-cabin skip: do NOT open doors
                            self._parking_target = None
                            self._active_target = None
                            if self.onboard or self.assigned_waiting:
                                self.route_stops = self._build_coherent_route()
                                if self.route_stops and abs(self.route_stops[0] - self.current_floor) > 1e-6:
                                    self._start_moving_to(self.route_stops[0])
                                else:
                                    self.state = ElevatorState.IDLE
                                    self.direction = Direction.IDLE
                                    self.idle_since = now
                            else:
                                self.state = ElevatorState.IDLE
                                self.direction = Direction.IDLE
                                self.idle_since = now
                            instant_speed = 0.0

        elif self.state == ElevatorState.DOOR_OPENING:
            self._door_timer -= dt
            if self._door_timer <= 1e-9:
                floor = int(round(self.current_floor))
                # 1. Disembark onboard passengers whose target is this floor
                alighting = [p for p in self.onboard if p.target == floor]
                self.onboard = [p for p in self.onboard if p.target != floor]
                for p in alighting:
                    p.dropoff_time = now
                    completed_calls.append(p)

                # 2. Board waiting passengers at this floor (FIFO, respecting capacity & load cell)
                waiting_here = [c for c in self.assigned_waiting if c.src == floor]
                waiting_elsewhere = [c for c in self.assigned_waiting if c.src != floor]
                waiting_here.sort(key=lambda c: c.time)

                boarded_count = 0
                still_waiting_here: list[CallRequest] = []
                for c in waiting_here:
                    if self.can_board(c):
                        c.pickup_time = now
                        self.onboard.append(c)
                        boarded_count += 1
                    else:
                        # Cabin full or weight limit reached: safely defer passenger
                        still_waiting_here.append(c)

                self.assigned_waiting = waiting_elsewhere + still_waiting_here

                # If anyone had to wait due to capacity, re-schedule this floor after dropoffs
                if still_waiting_here:
                    self._ensure_route_completeness()
                elif not self.route_stops and (self.onboard or self.assigned_waiting):
                    self.route_stops = self._build_coherent_route()

                # Trigger infrared door obstruction stochastically on active stops
                obstructed = False
                if (boarded_count > 0 or len(alighting) > 0) and sensor_cfg.door_obstruction_prob > 0:
                    if rng.random() < sensor_cfg.door_obstruction_prob:
                        obstructed = True
                        self._current_stop_obstructed = True
                        self.door_obstruction_count += 1

                self.total_stops += 1
                stop_events.append(
                    StopEvent(
                        time=now,
                        floor=floor,
                        elevator_id=self.id,
                        event_type="STOP",
                        passengers_boarded=boarded_count,
                        passengers_alighted=len(alighting),
                        onboard_after=len(self.onboard),
                        weight_after_kg=self.current_weight_kg,
                        door_obstructed=obstructed,
                    )
                )

                # Transition to concrete DOOR_OPEN dwelling state
                self.state = ElevatorState.DOOR_OPEN
                self._door_timer = self.door_open_dwell_time

        elif self.state == ElevatorState.DOOR_OPEN:
            # Allow late-arriving calls at this floor to board seamlessly while doors are open
            floor = int(round(self.current_floor))
            waiting_here = [c for c in self.assigned_waiting if c.src == floor]
            if waiting_here:
                waiting_elsewhere = [c for c in self.assigned_waiting if c.src != floor]
                waiting_here.sort(key=lambda c: c.time)
                still_waiting: list[CallRequest] = []
                for c in waiting_here:
                    if self.can_board(c):
                        c.pickup_time = now
                        self.onboard.append(c)
                    else:
                        still_waiting.append(c)
                self.assigned_waiting = waiting_elsewhere + still_waiting
                self._ensure_route_completeness()

            self._door_timer -= dt
            if self._door_timer <= 1e-9:
                extra_delay = (
                    sensor_cfg.door_obstruction_delay_sec if self._current_stop_obstructed else 0.0
                )
                self.state = ElevatorState.DOOR_CLOSING
                self._door_timer = self.config.close_time + extra_delay

        elif self.state == ElevatorState.DOOR_CLOSING:
            self._door_timer -= dt
            if self._door_timer <= 1e-9:
                self._current_stop_obstructed = False
                self._active_target = None
                self._ensure_route_completeness()

                # Check if a new call arrived at this exact floor while doors were closing
                floor = int(round(self.current_floor))
                while self.route_stops and abs(self.route_stops[0] - self.current_floor) < 1e-6:
                    same_floor = self.route_stops.pop(0)
                    if self._has_service_at_floor(same_floor):
                        self.state = ElevatorState.DOOR_OPENING
                        self._door_timer = self.config.open_time
                        break
                if self.state == ElevatorState.DOOR_CLOSING:
                    if self.route_stops:
                        self._start_moving_to(self.route_stops[0])
                    else:
                        self.state = ElevatorState.IDLE
                        self.direction = Direction.IDLE
                        self.idle_since = now

        # Hard shaft safety clamp
        self.current_floor = max(
            float(self.config.min_floor),
            min(float(self.config.max_floor), self.current_floor),
        )
        self.total_floors_traveled += abs(self.current_floor - prev_floor)

        # Update real-time cabin sensors
        self._update_sensors(instant_speed, sensor_cfg)

        return stop_events, completed_calls

    def _update_sensors(self, speed_fps: float, sensor_cfg: SensorConfig) -> None:
        """Refresh continuous cabin sensor telemetry readings."""
        if self.state == ElevatorState.DOOR_OPENING:
            open_frac = 1.0 - max(0.0, self._door_timer) / max(self.config.open_time, 1e-6)
        elif self.state == ElevatorState.DOOR_OPEN:
            open_frac = 1.0
        elif self.state == ElevatorState.DOOR_CLOSING:
            denom = max(self.config.close_time, 1e-6)
            open_frac = min(1.0, max(0.0, self._door_timer) / denom)
        else:
            open_frac = 0.0

        # Accelerometer vibration profile (higher during acceleration/braking)
        if self.state == ElevatorState.MOVING:
            if self._start_remaining > 0 or (
                self._active_target is not None and abs(self._active_target - self.current_floor) < 0.2
            ):
                vibration = sensor_cfg.vibration_nominal_g * 2.4
            else:
                vibration = sensor_cfg.vibration_nominal_g * 1.3
        else:
            vibration = sensor_cfg.vibration_nominal_g * 0.3

        self.sensors = SensorReadings(
            position_floor=self.current_floor,
            speed_fps=speed_fps,
            weight_kg=self.current_weight_kg,
            load_ratio=self.load_ratio,
            door_obstructed=self._current_stop_obstructed,
            vibration_g=vibration,
            door_open_fraction=max(0.0, min(1.0, open_frac)),
        )

    def to_snapshot(self) -> dict:
        """Return JSON-serializable state snapshot for GUI and ESP32 state sync."""
        return {
            "id": self.id,
            "current_floor": round(self.current_floor, 3),
            "state": self.state.value,
            "direction": int(self.direction),
            "route_stops": list(self.route_stops),
            "onboard_count": len(self.onboard),
            "onboard_targets": sorted({p.target for p in self.onboard}),
            "waiting_count": len(self.assigned_waiting),
            "waiting_calls": [
                {"call_id": c.call_id, "src": c.src, "target": c.target}
                for c in self.assigned_waiting
            ],
            "capacity_passengers": self.config.capacity_passengers,
            "max_weight_kg": self.config.max_weight_kg,
            "min_floor": self.config.min_floor,
            "max_floor": self.config.max_floor,
            "speed": self.config.speed,
            "total_stops": self.total_stops,
            "sensors": self.sensors.to_dict(),
        }
