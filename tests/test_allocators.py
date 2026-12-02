"""Unit and behavioral tests for allocation strategies and AllocatorFactory."""

from __future__ import annotations

from pathlib import Path

import pytest

from src.allocators import (
    AllocatorFactory,
    NearestCarAllocator,
    ScanLookAllocator,
    SmartDestinationDispatchAllocator,
)
from src.core import Building, BuildingConfig, CallRequest, ElevatorConfig, SimulationConfig
from src.generator import RequestGenerator
from src.simulator import Simulator

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"


def test_allocator_factory_creates_all_strategies() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    assert isinstance(AllocatorFactory.create("smart", cfg), SmartDestinationDispatchAllocator)
    assert isinstance(AllocatorFactory.create("scan_look", cfg), ScanLookAllocator)
    assert isinstance(AllocatorFactory.create("nearest", cfg), NearestCarAllocator)
    with pytest.raises(ValueError):
        AllocatorFactory.create("unknown_algo", cfg)


def test_zoned_shaft_eligibility_respected_by_all_allocators() -> None:
    b_cfg = BuildingConfig(name="Zoned", min_floor=-2, max_floor=10, lobby_floor=0)
    e0 = ElevatorConfig(0, 2.0, 2.0, 2.0, 1.0, 1.0, 8, 640.0, 0, -2, 10)
    e1 = ElevatorConfig(1, 4.0, 1.0, 1.0, 0.5, 0.5, 10, 800.0, 0, 0, 10)  # Cannot reach -2
    building = Building(b_cfg, [e0, e1])

    call = CallRequest(call_id=1, time=1.0, src=-2, target=5)
    for name in ("nearest", "scan_look", "smart"):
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
        for alg in ("nearest", "scan_look", "smart"):
            sim = Simulator(cfg, AllocatorFactory.create(alg, cfg), dt=0.1)
            sim.load_requests(calls)
            results[alg] = sim.run().metrics

        assert results["smart"].avg_wait_time < results["nearest"].avg_wait_time
        assert results["smart"].avg_wait_time < results["scan_look"].avg_wait_time
        assert results["smart"].avg_journey_time < results["nearest"].avg_journey_time
        assert results["smart"].total_stops < results["nearest"].total_stops
