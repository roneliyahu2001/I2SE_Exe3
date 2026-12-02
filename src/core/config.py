"""JSON configuration dataclasses and schema validation."""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional

import jsonschema

DEFAULT_SCHEMA_PATH = Path(__file__).resolve().parents[2] / "config" / "simulation_schema.json"


@dataclass(frozen=True)
class BuildingConfig:
    """Static building floor geometry."""

    name: str
    min_floor: int
    max_floor: int
    lobby_floor: int = 0


@dataclass(frozen=True)
class ElevatorConfig:
    """Static mechanical, kinematic, and capacity parameters for an elevator."""

    id: int
    speed: float
    open_time: float
    close_time: float
    start_time: float
    stop_time: float
    capacity_passengers: int
    max_weight_kg: float
    initial_floor: int
    min_floor: int
    max_floor: int


@dataclass(frozen=True)
class RushHourWindow:
    """Time-bounded surge window for the traffic generator."""

    start_sec: float
    end_sec: float
    rate_multiplier: float
    pattern: Optional[str] = None


@dataclass(frozen=True)
class GeneratorConfig:
    """Parameters governing synthetic time-based request generation."""

    duration_sec: float
    request_rate_per_min: float
    traffic_pattern: str
    rush_hour_windows: tuple[RushHourWindow, ...] = field(default_factory=tuple)
    random_seed: int = 42


@dataclass(frozen=True)
class SensorConfig:
    """Cabin weight distribution and physical fault/obstruction parameters."""

    avg_passenger_weight_kg: float = 75.0
    passenger_weight_std_kg: float = 10.0
    door_obstruction_prob: float = 0.04
    door_obstruction_delay_sec: float = 2.5
    vibration_nominal_g: float = 0.05


@dataclass(frozen=True)
class ESP32Config:
    """Hardware-in-the-loop connectivity parameters for the ESP32 controller."""

    mode: str = "local"
    wifi_host: str = "127.0.0.1"
    wifi_port: int = 8765
    ble_device_name: str = "SmartElevator-ESP32"
    timeout_ms: int = 1500


@dataclass(frozen=True)
class SimulationConfig:
    """Root validated configuration for a simulation scenario."""

    scenario_name: str
    description: str
    building: BuildingConfig
    elevators: tuple[ElevatorConfig, ...]
    generator: GeneratorConfig
    sensors: SensorConfig
    esp32: ESP32Config

    @classmethod
    def load_schema(cls, schema_path: Path = DEFAULT_SCHEMA_PATH) -> dict[str, Any]:
        """Load the JSON schema definition from disk."""
        with schema_path.open("r", encoding="utf-8") as fh:
            return json.load(fh)

    @classmethod
    def validate_dict(cls, data: dict[str, Any], schema_path: Path = DEFAULT_SCHEMA_PATH) -> None:
        """Validate raw configuration dictionary against JSON schema and semantic rules."""
        schema = cls.load_schema(schema_path)
        jsonschema.validate(instance=data, schema=schema)

        b = data["building"]
        if b["min_floor"] >= b["max_floor"]:
            raise ValueError("building.min_floor must be strictly less than building.max_floor")
        if not (b["min_floor"] <= b["lobby_floor"] <= b["max_floor"]):
            raise ValueError("building.lobby_floor must lie within [min_floor, max_floor]")

        seen_ids: set[int] = set()
        for e in data["elevators"]:
            if e["id"] in seen_ids:
                raise ValueError(f"Duplicate elevator id detected: {e['id']}")
            seen_ids.add(e["id"])
            if e["min_floor"] >= e["max_floor"]:
                raise ValueError(f"Elevator {e['id']}: min_floor must be < max_floor")
            if e["min_floor"] < b["min_floor"] or e["max_floor"] > b["max_floor"]:
                raise ValueError(
                    f"Elevator {e['id']} floor range [{e['min_floor']}, {e['max_floor']}] "
                    f"exceeds building bounds [{b['min_floor']}, {b['max_floor']}]"
                )
            if not (e["min_floor"] <= e["initial_floor"] <= e["max_floor"]):
                raise ValueError(f"Elevator {e['id']} initial_floor out of service range")

        for win in data["generator"]["rush_hour_windows"]:
            if win["start_sec"] >= win["end_sec"]:
                raise ValueError("rush_hour_window start_sec must be < end_sec")

    @classmethod
    def from_dict(cls, data: dict[str, Any], schema_path: Path = DEFAULT_SCHEMA_PATH) -> SimulationConfig:
        """Validate and construct a typed SimulationConfig from a dictionary."""
        cls.validate_dict(data, schema_path=schema_path)

        building = BuildingConfig(**data["building"])
        elevators = tuple(ElevatorConfig(**e) for e in data["elevators"])
        windows = tuple(RushHourWindow(**w) for w in data["generator"]["rush_hour_windows"])
        generator = GeneratorConfig(
            duration_sec=float(data["generator"]["duration_sec"]),
            request_rate_per_min=float(data["generator"]["request_rate_per_min"]),
            traffic_pattern=str(data["generator"]["traffic_pattern"]),
            rush_hour_windows=windows,
            random_seed=int(data["generator"]["random_seed"]),
        )
        sensors = SensorConfig(**data["sensors"])
        esp32 = ESP32Config(**data["esp32"])
        return cls(
            scenario_name=str(data.get("scenario_name", building.name)),
            description=str(data.get("description", "")),
            building=building,
            elevators=elevators,
            generator=generator,
            sensors=sensors,
            esp32=esp32,
        )

    @classmethod
    def from_json(cls, path: str | Path, schema_path: Path = DEFAULT_SCHEMA_PATH) -> SimulationConfig:
        """Read, validate, and construct a SimulationConfig from a JSON file."""
        config_path = Path(path)
        with config_path.open("r", encoding="utf-8") as fh:
            data = json.load(fh)
        return cls.from_dict(data, schema_path=schema_path)

    def to_dict(self) -> dict[str, Any]:
        """Serialize configuration back into a JSON-compatible dictionary."""
        return {
            "scenario_name": self.scenario_name,
            "description": self.description,
            "building": {
                "name": self.building.name,
                "min_floor": self.building.min_floor,
                "max_floor": self.building.max_floor,
                "lobby_floor": self.building.lobby_floor,
            },
            "elevators": [
                {
                    "id": e.id,
                    "speed": e.speed,
                    "open_time": e.open_time,
                    "close_time": e.close_time,
                    "start_time": e.start_time,
                    "stop_time": e.stop_time,
                    "capacity_passengers": e.capacity_passengers,
                    "max_weight_kg": e.max_weight_kg,
                    "initial_floor": e.initial_floor,
                    "min_floor": e.min_floor,
                    "max_floor": e.max_floor,
                }
                for e in self.elevators
            ],
            "generator": {
                "duration_sec": self.generator.duration_sec,
                "request_rate_per_min": self.generator.request_rate_per_min,
                "traffic_pattern": self.generator.traffic_pattern,
                "rush_hour_windows": [
                    {
                        "start_sec": w.start_sec,
                        "end_sec": w.end_sec,
                        "rate_multiplier": w.rate_multiplier,
                        **({"pattern": w.pattern} if w.pattern else {}),
                    }
                    for w in self.generator.rush_hour_windows
                ],
                "random_seed": self.generator.random_seed,
            },
            "sensors": {
                "avg_passenger_weight_kg": self.sensors.avg_passenger_weight_kg,
                "passenger_weight_std_kg": self.sensors.passenger_weight_std_kg,
                "door_obstruction_prob": self.sensors.door_obstruction_prob,
                "door_obstruction_delay_sec": self.sensors.door_obstruction_delay_sec,
                "vibration_nominal_g": self.sensors.vibration_nominal_g,
            },
            "esp32": {
                "mode": self.esp32.mode,
                "wifi_host": self.esp32.wifi_host,
                "wifi_port": self.esp32.wifi_port,
                "ble_device_name": self.esp32.ble_device_name,
                "timeout_ms": self.esp32.timeout_ms,
            },
        }
