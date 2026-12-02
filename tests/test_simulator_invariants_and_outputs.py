"""System-wide invariant, online-strictness, and CSV output compliance tests."""

from __future__ import annotations

import csv
from pathlib import Path

import pytest

from src.allocators import AllocatorFactory
from src.core import CallRequest, SimulationConfig
from src.generator import RequestGenerator
from src.simulator import Simulator

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"
SCENARIOS = [
    "default_building.json",
    "morning_up_peak.json",
    "evening_down_peak.json",
    "mixed_interfloor.json",
    "stress_test.json",
]


@pytest.mark.parametrize("scenario_file", SCENARIOS)
@pytest.mark.parametrize("allocator_name", ["fcfs", "nearest", "scan_look", "smart"])
def test_simulation_invariants_across_all_scenarios(
    scenario_file: str,
    allocator_name: str,
    tmp_path: Path,
) -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / scenario_file)
    calls = RequestGenerator(cfg).generate()

    sim = Simulator(cfg, AllocatorFactory.create(allocator_name, cfg), dt=0.1)
    sim.load_requests(calls)
    result = sim.run()

    # Invariant 1: 100% completion
    assert result.metrics.total_requests == len(calls)
    assert result.metrics.completed_requests == len(calls)

    # Invariant 2: Causality & valid assignment for every passenger
    elev_map = {e.id: e for e in cfg.elevators}
    for c in result.allocated_calls:
        assert c.elevator_id in elev_map
        ec = elev_map[c.elevator_id]
        assert ec.min_floor <= c.src <= ec.max_floor
        assert ec.min_floor <= c.target <= ec.max_floor
        assert c.pickup_time is not None and c.dropoff_time is not None
        assert c.pickup_time >= c.time - 1e-6
        assert c.dropoff_time > c.pickup_time

    # Invariant 3: Stop events respect shaft bounds and capacity/weight limits
    assert len(result.stop_events) > 0
    for s in result.stop_events:
        ec = elev_map[s.elevator_id]
        assert ec.min_floor <= s.floor <= ec.max_floor
        assert 0 <= s.onboard_after <= ec.capacity_passengers
        assert 0.0 <= s.weight_after_kg <= ec.max_weight_kg + 1e-5

    # Invariant 4: Exported CSV outputs strictly match required formats (both separate & combined)
    exported = result.export_csvs(tmp_path, include_combined=True)
    with exported["allocated_requests"].open("r", encoding="utf-8") as fh:
        alloc_rows = list(csv.reader(fh))
    assert alloc_rows[0] == ["time", "src", "target", "elevator_id"]
    assert len(alloc_rows) == len(calls) + 1
    prev_t = -1.0
    for row in alloc_rows[1:]:
        t_val, src_v, dst_v, eid_v = float(row[0]), int(row[1]), int(row[2]), int(row[3])
        assert t_val >= prev_t - 1e-6
        assert src_v != dst_v
        assert eid_v in elev_map
        prev_t = t_val

    with exported["elevator_stops"].open("r", encoding="utf-8") as fh:
        stop_rows = list(csv.reader(fh))
    assert stop_rows[0] == ["time", "floor", "elevator_id"]
    assert len(stop_rows) == len(result.stop_events) + 1
    prev_st = -1.0
    for row in stop_rows[1:]:
        st_val, fl_v, eid_v = float(row[0]), int(row[1]), int(row[2])
        assert st_val >= prev_st - 1e-6
        assert eid_v in elev_map
        assert elev_map[eid_v].min_floor <= fl_v <= elev_map[eid_v].max_floor
        prev_st = st_val

    # Combined chronological output compliance (REQUEST + STOP interleaved)
    assert exported["combined_simulation_output"].exists()
    assert exported["simulation_output"].exists()
    with exported["combined_simulation_output"].open("r", encoding="utf-8") as fh:
        comb_rows = list(csv.reader(fh))
    assert len(comb_rows) == len(calls) + len(result.stop_events)
    prev_ct = -1.0
    req_count = 0
    stop_count = 0
    for row in comb_rows:
        tag = row[0]
        ct = float(row[1])
        assert ct >= prev_ct - 1e-6
        prev_ct = ct
        if tag == "REQUEST":
            assert len(row) == 5
            assert int(row[4]) in elev_map
            req_count += 1
        elif tag == "STOP":
            assert len(row) == 4
            assert int(row[3]) in elev_map
            stop_count += 1
        else:
            pytest.fail(f"Unexpected combined CSV tag: {tag}")
    assert req_count == len(calls)
    assert stop_count == len(result.stop_events)


def test_strict_online_no_future_lookahead() -> None:
    """Appending future calls after t=30s MUST NOT alter any allocation before t=30s."""
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    early_calls = [
        CallRequest(1, 1.0, 0, 8, 75.0),
        CallRequest(2, 3.5, 0, 12, 75.0),
        CallRequest(3, 7.0, 9, 0, 75.0),
        CallRequest(4, 14.0, 2, 11, 75.0),
    ]
    extra_future_calls = early_calls + [
        CallRequest(5, 45.0, 0, 14, 75.0),
        CallRequest(6, 46.0, 0, 14, 75.0),
        CallRequest(7, 47.0, 14, 0, 75.0),
    ]

    sim_a = Simulator(cfg, AllocatorFactory.create("smart", cfg), dt=0.1, sensor_seed=123)
    sim_a.load_requests(early_calls)
    res_a = sim_a.run()

    sim_b = Simulator(cfg, AllocatorFactory.create("smart", cfg), dt=0.1, sensor_seed=123)
    sim_b.load_requests(extra_future_calls)
    res_b = sim_b.run()

    assigned_a = [c.elevator_id for c in res_a.allocated_calls[:4]]
    assigned_b = [c.elevator_id for c in res_b.allocated_calls[:4]]
    assert assigned_a == assigned_b


def test_live_call_injection() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    sim = Simulator(cfg, AllocatorFactory.create("smart", cfg), dt=0.1)
    sim.load_requests([])
    injected = sim.inject_call(src=0, target=10)
    assert injected.elevator_id is not None
    res = sim.run()
    assert res.metrics.completed_requests == 1


def test_fail_fast_validation_on_csv_load_and_simulator(tmp_path: Path) -> None:
    """Out-of-bounds floors, overweight passengers, and bad CSV rows fail immediately at load time."""
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")

    # 1. CSV out-of-bounds floor fails immediately in RequestGenerator.load_csv
    bad_floor_csv = tmp_path / "bad_floor.csv"
    bad_floor_csv.write_text("time,src,target\n1.0,0,99\n", encoding="utf-8")
    with pytest.raises(ValueError, match="out of building bounds"):
        RequestGenerator.load_csv(bad_floor_csv, config=cfg)

    # 2. CSV src == target fails immediately
    bad_same_csv = tmp_path / "bad_same.csv"
    bad_same_csv.write_text("time,src,target\n1.0,5,5\n", encoding="utf-8")
    with pytest.raises(ValueError, match="cannot equal target"):
        RequestGenerator.load_csv(bad_same_csv, config=cfg)

    # 3. CSV negative time fails immediately
    bad_time_csv = tmp_path / "bad_time.csv"
    bad_time_csv.write_text("time,src,target\n-2.0,0,5\n", encoding="utf-8")
    with pytest.raises(ValueError, match="negative call time"):
        RequestGenerator.load_csv(bad_time_csv, config=cfg)

    # 4. Simulator.load_requests rejects out-of-bounds floor
    sim = Simulator(cfg, AllocatorFactory.create("smart", cfg), dt=0.1)
    with pytest.raises(ValueError, match="out of building bounds"):
        sim.load_requests([CallRequest(1, 1.0, 0, 50, 75.0)])

    # 5. Simulator.load_requests rejects overweight passenger exceeding max elevator weight limit
    with pytest.raises(ValueError, match="exceeds max eligible elevator weight limit"):
        sim.load_requests([CallRequest(1, 1.0, 0, 5, 1500.0)])
