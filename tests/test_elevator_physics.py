"""Unit tests for elevator kinematics, state machine, capacity safety, and cabin sensors."""

from __future__ import annotations

import random

import pytest

from src.core import (
    CallRequest,
    Direction,
    Elevator,
    ElevatorConfig,
    ElevatorState,
    SensorConfig,
)


def _make_elevator(
    capacity: int = 2,
    max_weight: float = 160.0,
    speed: float = 2.0,
) -> Elevator:
    cfg = ElevatorConfig(
        id=0,
        speed=speed,
        open_time=1.0,
        close_time=1.0,
        start_time=1.0,
        stop_time=1.0,
        capacity_passengers=capacity,
        max_weight_kg=max_weight,
        initial_floor=0,
        min_floor=0,
        max_floor=10,
    )
    return Elevator(cfg)


def test_exact_kinematic_travel_time_formula() -> None:
    elev = _make_elevator(speed=2.5)
    # start (1.0) + 10 / 2.5 (4.0) + stop (1.0) = 6.0s
    assert elev.estimate_travel_time(0.0, 10.0, already_moving=False) == pytest.approx(6.0)
    assert elev.estimate_travel_time(0.0, 10.0, already_moving=True) == pytest.approx(5.0)
    assert elev.estimate_travel_time(4.0, 4.0) == pytest.approx(0.0)


def test_single_passenger_fsm_lifecycle_and_sensors() -> None:
    elev = _make_elevator(capacity=4, max_weight=320.0, speed=2.0)
    sensor_cfg = SensorConfig(door_obstruction_prob=0.0)
    rng = random.Random(1)

    call = CallRequest(call_id=1, time=0.0, src=0, target=4, weight_kg=80.0)
    elev.assign_call(call)

    stops = []
    completed = []
    states_seen = set()
    now = 0.0
    for _ in range(300):
        s, c = elev.step(now=now, dt=0.1, rng=rng, sensor_cfg=sensor_cfg)
        states_seen.add(elev.state)
        stops.extend(s)
        completed.extend(c)
        assert 0.0 <= elev.sensors.position_floor <= 10.0
        assert 0.0 <= elev.sensors.load_ratio <= 1.0 + 1e-6
        assert elev.sensors.vibration_g > 0.0
        now = round(now + 0.1, 3)
        if completed and elev.state == ElevatorState.IDLE:
            break

    assert ElevatorState.DOOR_OPEN in states_seen
    assert ElevatorState.DOOR_OPENING in states_seen
    assert ElevatorState.DOOR_CLOSING in states_seen
    assert len(completed) == 1
    assert len(stops) == 2
    assert stops[0].floor == 0 and stops[0].passengers_boarded == 1
    assert stops[1].floor == 4 and stops[1].passengers_alighted == 1
    assert call.pickup_time is not None and call.dropoff_time is not None
    assert call.dropoff_time > call.pickup_time
    assert elev.current_floor == pytest.approx(4.0)
    assert elev.passenger_count == 0
    assert elev.sensors.weight_kg == pytest.approx(0.0)


def test_capacity_and_weight_limits_defer_and_still_serve_everyone() -> None:
    # Capacity 2 passengers OR 150kg max: 3 passengers at 80kg -> only 1 can board at a time!
    elev = _make_elevator(capacity=2, max_weight=150.0, speed=2.0)
    sensor_cfg = SensorConfig(door_obstruction_prob=0.0)
    rng = random.Random(7)

    calls = [
        CallRequest(call_id=1, time=0.0, src=0, target=3, weight_kg=80.0),
        CallRequest(call_id=2, time=0.0, src=0, target=5, weight_kg=80.0),
        CallRequest(call_id=3, time=0.0, src=0, target=2, weight_kg=80.0),
    ]
    for c in calls:
        elev.assign_call(c)

    completed = []
    now = 0.0
    for _ in range(1500):
        _, done = elev.step(now=now, dt=0.1, rng=rng, sensor_cfg=sensor_cfg)
        completed.extend(done)
        # Hard invariant at every tick: never exceed passenger capacity or load cell limit
        assert elev.passenger_count <= elev.config.capacity_passengers
        assert elev.current_weight_kg <= elev.config.max_weight_kg + 1e-6
        now = round(now + 0.1, 3)
        if len(completed) == len(calls):
            break

    assert len(completed) == 3
    for c in calls:
        assert c.pickup_time is not None and c.dropoff_time is not None
        assert c.dropoff_time > c.pickup_time


def test_door_obstruction_sensor_adds_delay_and_counts_event() -> None:
    elev_clean = _make_elevator()
    elev_obstructed = _make_elevator()

    c1 = CallRequest(call_id=1, time=0.0, src=0, target=4, weight_kg=70.0)
    c2 = CallRequest(call_id=1, time=0.0, src=0, target=4, weight_kg=70.0)
    elev_clean.assign_call(c1)
    elev_obstructed.assign_call(c2)

    cfg_clean = SensorConfig(door_obstruction_prob=0.0, door_obstruction_delay_sec=3.0)
    cfg_obs = SensorConfig(door_obstruction_prob=1.0, door_obstruction_delay_sec=3.0)
    rng1, rng2 = random.Random(5), random.Random(5)

    for i in range(400):
        t = round(i * 0.1, 3)
        elev_clean.step(t, 0.1, rng1, cfg_clean)
        elev_obstructed.step(t, 0.1, rng2, cfg_obs)

    assert elev_clean.door_obstruction_count == 0
    assert elev_obstructed.door_obstruction_count >= 1
    assert c1.dropoff_time is not None and c2.dropoff_time is not None
    assert c2.dropoff_time > c1.dropoff_time + 2.5


def test_no_phantom_door_stops_on_full_elevator() -> None:
    """A full cabin with nobody alighting at a floor must NOT open doors there."""
    elev = _make_elevator(capacity=1, max_weight=100.0, speed=2.0)
    sensor_cfg = SensorConfig(door_obstruction_prob=0.0)
    rng = random.Random(11)

    # Passenger 1 boards at floor 0 heading to floor 8 (cabin is now at 100% capacity)
    p1 = CallRequest(call_id=1, time=0.0, src=0, target=8, weight_kg=80.0)
    elev.assign_call(p1)

    # Step until p1 is onboard and elevator is moving upward toward floor 8
    now = 0.0
    for _ in range(80):
        elev.step(now, 0.1, rng, sensor_cfg)
        now = round(now + 0.1, 3)
        if elev.passenger_count == 1 and elev.state == ElevatorState.MOVING:
            break
    assert elev.passenger_count == 1

    # Assign Passenger 2 waiting at floor 4 -> floor 9 while cabin is FULL
    p2 = CallRequest(call_id=2, time=now, src=4, target=9, weight_kg=80.0)
    elev.assign_call(p2, planned_route=[4, 8, 9])  # Deliberately force floor 4 ahead of 8

    all_stops = []
    completed = []
    for _ in range(800):
        stops, done = elev.step(now, 0.1, rng, sensor_cfg)
        all_stops.extend(stops)
        completed.extend(done)
        now = round(now + 0.1, 3)
        if len(completed) == 2:
            break

    assert len(completed) == 2
    # Every single StopEvent MUST have boarded or alighted at least 1 passenger (ZERO phantom stops!)
    for s in all_stops:
        assert (s.passengers_boarded + s.passengers_alighted) > 0


def test_deceleration_timer_resets_when_target_updates_mid_flight() -> None:
    """Extending _active_target while decelerating in same direction resets _stop_remaining."""
    elev = _make_elevator(capacity=4, max_weight=320.0, speed=2.0)
    sensor_cfg = SensorConfig(door_obstruction_prob=0.0)
    rng = random.Random(3)

    elev.state = ElevatorState.MOVING
    elev.direction = Direction.UP
    elev.current_floor = 4.0
    elev._active_target = 4
    elev._start_remaining = 0.0
    elev._stop_remaining = 0.3  # Mid-deceleration (< stop_time=1.0)
    elev.route_stops = [7]

    elev.step(10.0, 0.1, rng, sensor_cfg)
    assert elev._active_target == 7
    assert elev._stop_remaining == pytest.approx(elev.config.stop_time)
