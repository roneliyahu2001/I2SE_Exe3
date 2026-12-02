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
    now = 0.0
    for _ in range(300):
        s, c = elev.step(now=now, dt=0.1, rng=rng, sensor_cfg=sensor_cfg)
        stops.extend(s)
        completed.extend(c)
        assert 0.0 <= elev.sensors.position_floor <= 10.0
        assert 0.0 <= elev.sensors.load_ratio <= 1.0 + 1e-6
        assert elev.sensors.vibration_g > 0.0
        now = round(now + 0.1, 3)
        if completed and elev.state == ElevatorState.IDLE:
            break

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
