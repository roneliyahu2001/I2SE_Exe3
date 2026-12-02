"""Unit and behavioral tests for allocation strategies and AllocatorFactory."""

from __future__ import annotations

from pathlib import Path

import pytest

from src.allocators import (
    AllocatorFactory,
    FCFSAllocator,
    NearestCarAllocator,
    ScanLookAllocator,
    SmartDestinationDispatchAllocator,
)
from src.core import (
    Building,
    BuildingConfig,
    CallRequest,
    ElevatorConfig,
    ElevatorState,
    SensorConfig,
    SimulationConfig,
)
from src.generator import RequestGenerator
from src.simulator import Simulator

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"


def test_allocator_factory_creates_all_strategies() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    assert isinstance(AllocatorFactory.create("smart", cfg), SmartDestinationDispatchAllocator)
    assert isinstance(AllocatorFactory.create("scan_look", cfg), ScanLookAllocator)
    assert isinstance(AllocatorFactory.create("nearest", cfg), NearestCarAllocator)
    assert isinstance(AllocatorFactory.create("fcfs", cfg), FCFSAllocator)
    with pytest.raises(ValueError):
        AllocatorFactory.create("unknown_algo", cfg)


def test_zoned_shaft_eligibility_respected_by_all_allocators() -> None:
    b_cfg = BuildingConfig(name="Zoned", min_floor=-2, max_floor=10, lobby_floor=0)
    e0 = ElevatorConfig(0, 2.0, 2.0, 2.0, 1.0, 1.0, 8, 640.0, 0, -2, 10)
    e1 = ElevatorConfig(1, 4.0, 1.0, 1.0, 0.5, 0.5, 10, 800.0, 0, 0, 10)  # Cannot reach -2
    building = Building(b_cfg, [e0, e1])

    call = CallRequest(call_id=1, time=1.0, src=-2, target=5)
    for name in ("fcfs", "nearest", "scan_look", "smart"):
        alloc = AllocatorFactory.create(name)
        alloc.initialize(building)
        chosen = alloc.allocate(call, building, 1.0)
        assert chosen == 0


def test_smart_allocator_groups_matching_destination_calls() -> None:
    b_cfg = BuildingConfig(name="GroupingTower", min_floor=0, max_floor=12, lobby_floor=0)
    e0 = ElevatorConfig(0, 2.5, 2.0, 2.0, 1.2, 1.2, 8, 640.0, 0, 0, 12)
    e1 = ElevatorConfig(1, 2.5, 2.0, 2.0, 1.2, 1.2, 8, 640.0, 0, 0, 12)
    building = Building(b_cfg, [e0, e1])

    alloc = SmartDestinationDispatchAllocator()
    alloc.initialize(building)

    # First call: 0 -> 10 assigned to E0 (with route [0, 10])
    c1 = CallRequest(call_id=1, time=0.0, src=0, target=10)
    eid1 = alloc.allocate(c1, building, 0.0)
    building.get_elevator(eid1).assign_call(c1, alloc.get_planned_route(eid1))

    # Second call immediately after: same 0 -> 10 should group onto the SAME elevator
    # (0 extra stops!) rather than dispatching a second empty car to the exact same floor.
    c2 = CallRequest(call_id=2, time=0.2, src=0, target=10)
    eid2 = alloc.allocate(c2, building, 0.2)
    assert eid2 == eid1


def test_smart_allocator_outperforms_baselines_on_up_peak_and_stress() -> None:
    for scen in ("morning_up_peak.json", "stress_test.json"):
        cfg = SimulationConfig.from_json(CONFIG_DIR / scen)
        calls = RequestGenerator(cfg).generate()

        results = {}
        for alg in ("fcfs", "nearest", "scan_look", "smart"):
            sim = Simulator(cfg, AllocatorFactory.create(alg, cfg), dt=0.1)
            sim.load_requests(calls)
            results[alg] = sim.run().metrics

        assert results["smart"].avg_wait_time < results["fcfs"].avg_wait_time
        assert results["smart"].avg_wait_time < results["nearest"].avg_wait_time
        assert results["smart"].avg_wait_time < results["scan_look"].avg_wait_time
        assert results["smart"].avg_journey_time < results["nearest"].avg_journey_time
        assert results["smart"].total_stops < results["nearest"].total_stops


@pytest.mark.parametrize("traffic_mode", ["mixed", "up_peak", "down_peak"])
def test_idle_parking_stability_zero_thrashing(traffic_mode: str) -> None:
    """Over 600s of continuous idle time, elevators settle once and NEVER ping-pong."""
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    alloc = SmartDestinationDispatchAllocator(enable_idle_parking=True)
    sim = Simulator(cfg, alloc, dt=0.1)
    sim.load_requests([])
    alloc.initialize(sim.building)
    alloc._traffic_mode = traffic_mode

    # First 150s: allow initial one-time positioning to settle
    for _ in range(1500):
        sim.step()
    floors_after_settle = sum(e.total_floors_traveled for e in sim.building.elevators)

    # Next 450s: strictly ZERO thrashing movement
    for _ in range(4500):
        sim.step()
    floors_after_long_idle = sum(e.total_floors_traveled for e in sim.building.elevators)

    assert floors_after_long_idle == pytest.approx(floors_after_settle, abs=1e-6)


def test_door_opening_cost_estimation_has_no_unserved_penalty() -> None:
    """When doors are DOOR_OPENING at floor 0 (popped from route), waiting call at 0 is served cleanly."""
    b_cfg = BuildingConfig(name="DoorCostTest", min_floor=0, max_floor=10, lobby_floor=0)
    e0 = ElevatorConfig(0, 2.0, 2.0, 2.0, 1.0, 1.0, 8, 640.0, 0, 0, 10)
    building = Building(b_cfg, [e0])
    elev = building.get_elevator(0)

    c1 = CallRequest(call_id=1, time=0.0, src=0, target=6, weight_kg=75.0)
    elev.state = ElevatorState.DOOR_OPENING
    elev._door_timer = 1.0
    elev.current_floor = 0.0
    elev.assigned_waiting = [c1]
    elev.route_stops = [6]  # Floor 0 already popped when DOOR_OPENING began!

    alloc = SmartDestinationDispatchAllocator()
    cost = alloc._simulate_route_cost(
        elev=elev,
        route=list(elev.route_stops),
        onboard=elev.onboard,
        waiting=elev.assigned_waiting,
        current_time=1.0,
    )
    # Without the fix, this incurred +180.0 artificial unserved penalty (> 190.0)
    assert cost < 40.0
