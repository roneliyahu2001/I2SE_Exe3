"""Unit tests for JSON configuration validation and the NHPP request generator."""

from __future__ import annotations

import copy
import csv
from pathlib import Path

import jsonschema
import pytest

from src.core import SimulationConfig
from src.generator import RequestGenerator

CONFIG_DIR = Path(__file__).resolve().parents[1] / "config"
SCENARIO_FILES = sorted(
    p for p in CONFIG_DIR.glob("*.json") if p.name != "simulation_schema.json"
)


@pytest.mark.parametrize("cfg_path", SCENARIO_FILES, ids=lambda p: p.stem)
def test_all_scenario_configs_validate_cleanly(cfg_path: Path) -> None:
    cfg = SimulationConfig.from_json(cfg_path)
    assert cfg.building.min_floor < cfg.building.max_floor
    assert cfg.building.min_floor <= cfg.building.lobby_floor <= cfg.building.max_floor
    assert len(cfg.elevators) >= 1


def test_invalid_config_rejects_duplicate_elevator_ids() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    raw = cfg.to_dict()
    raw["elevators"][1]["id"] = raw["elevators"][0]["id"]
    with pytest.raises(ValueError, match="Duplicate elevator id"):
        SimulationConfig.from_dict(raw)


def test_invalid_config_rejects_elevator_out_of_building_bounds() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    raw = cfg.to_dict()
    raw["elevators"][0]["max_floor"] = raw["building"]["max_floor"] + 5
    with pytest.raises(ValueError, match="exceeds building bounds"):
        SimulationConfig.from_dict(raw)


def test_invalid_config_rejects_bad_schema_field() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    raw = cfg.to_dict()
    raw["elevators"][0]["speed"] = -1.0
    with pytest.raises(jsonschema.ValidationError):
        SimulationConfig.from_dict(raw)


def test_invalid_rush_hour_window_rejected() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    raw = cfg.to_dict()
    raw["generator"]["rush_hour_windows"] = [
        {"start_sec": 300.0, "end_sec": 100.0, "rate_multiplier": 2.0}
    ]
    with pytest.raises(ValueError, match="start_sec must be < end_sec"):
        SimulationConfig.from_dict(raw)


def test_request_generator_determinism_and_constraints() -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "morning_up_peak.json")
    calls_a = RequestGenerator(cfg).generate()
    calls_b = RequestGenerator(cfg).generate()

    assert len(calls_a) > 50
    assert [(c.time, c.src, c.target, c.weight_kg) for c in calls_a] == [
        (c.time, c.src, c.target, c.weight_kg) for c in calls_b
    ]

    for idx, c in enumerate(calls_a):
        assert c.src != c.target
        assert 0.0 <= c.time <= cfg.generator.duration_sec
        if idx > 0:
            assert c.time >= calls_a[idx - 1].time
        assert any(
            e.min_floor <= c.src <= e.max_floor and e.min_floor <= c.target <= e.max_floor
            for e in cfg.elevators
        )

    # Up-peak pattern must predominantly originate at lobby/basement going upward
    up_calls = sum(1 for c in calls_a if c.target > c.src)
    assert up_calls / len(calls_a) > 0.70


def test_request_csv_strict_format_and_roundtrip(tmp_path: Path) -> None:
    cfg = SimulationConfig.from_json(CONFIG_DIR / "default_building.json")
    calls = RequestGenerator(cfg).generate()
    csv_path = tmp_path / "requests.csv"
    RequestGenerator.save_csv(calls, csv_path)

    with csv_path.open("r", encoding="utf-8") as fh:
        rows = list(csv.reader(fh))
    assert rows[0] == ["time", "src", "target"]
    assert len(rows) == len(calls) + 1

    reloaded = RequestGenerator.load_csv(csv_path, sensor_cfg=cfg.sensors, seed=cfg.generator.random_seed)
    assert len(reloaded) == len(calls)
    for orig, loaded in zip(calls, reloaded):
        assert orig.time == pytest.approx(loaded.time, abs=1e-3)
        assert orig.src == loaded.src
        assert orig.target == loaded.target
