"""Building aggregate managing the floor geometry and elevator fleet."""

from __future__ import annotations

from typing import Sequence

from src.core.config import BuildingConfig, ElevatorConfig
from src.core.elevator import Elevator


class Building:
    """Domain aggregate representing a multi-floor building and its smart elevator bank."""

    def __init__(
        self,
        config: BuildingConfig,
        elevator_configs: Sequence[ElevatorConfig],
    ) -> None:
        self.config: BuildingConfig = config
        self.elevators: list[Elevator] = [Elevator(ec) for ec in elevator_configs]
        self._elevator_map: dict[int, Elevator] = {e.id: e for e in self.elevators}

    @property
    def min_floor(self) -> int:
        return self.config.min_floor

    @property
    def max_floor(self) -> int:
        return self.config.max_floor

    @property
    def lobby_floor(self) -> int:
        return self.config.lobby_floor

    @property
    def num_floors(self) -> int:
        return self.config.max_floor - self.config.min_floor + 1

    def is_valid_floor(self, floor: int) -> bool:
        """Return True if floor lies within building limits."""
        return self.config.min_floor <= floor <= self.config.max_floor

    def get_elevator(self, elevator_id: int) -> Elevator:
        """Look up an elevator by its unique ID."""
        if elevator_id not in self._elevator_map:
            raise KeyError(f"Unknown elevator_id: {elevator_id}")
        return self._elevator_map[elevator_id]

    def eligible_elevators(self, src: int, target: int) -> list[Elevator]:
        """Return all elevators whose shaft range covers both src and target."""
        return [e for e in self.elevators if e.can_serve(src, target)]

    def to_snapshot(self) -> dict:
        """Return JSON-serializable snapshot of building geometry and elevator fleet."""
        return {
            "name": self.config.name,
            "min_floor": self.config.min_floor,
            "max_floor": self.config.max_floor,
            "lobby_floor": self.config.lobby_floor,
            "elevators": [e.to_snapshot() for e in self.elevators],
        }
