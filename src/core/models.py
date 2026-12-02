"""Core domain models for the Smart Elevator Allocation System."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import Optional


class Direction(IntEnum):
    """Vertical travel direction of an elevator or passenger call."""

    DOWN = -1
    IDLE = 0
    UP = 1


class ElevatorState(str, Enum):
    """Finite state machine states for a physical elevator cabin."""

    IDLE = "IDLE"
    MOVING = "MOVING"
    DOOR_OPENING = "DOOR_OPENING"
    DOOR_OPEN = "DOOR_OPEN"
    DOOR_CLOSING = "DOOR_CLOSING"


@dataclass
class CallRequest:
    """Represents a single destination-dispatch elevator passenger call.

    Attributes:
        call_id: Unique sequential identifier for the request.
        time: Arrival timestamp in seconds (strictly non-negative).
        src: Origin floor where the passenger requests pickup.
        target: Destination floor selected by the passenger before boarding.
        weight_kg: Passenger mass in kilograms, sensed by cabin load cell.
        elevator_id: ID of the elevator assigned by the online allocator.
        pickup_time: Timestamp when the passenger boarded the elevator.
        dropoff_time: Timestamp when the passenger disembarked at target.
    """

    call_id: int
    time: float
    src: int
    target: int
    weight_kg: float = 75.0
    elevator_id: Optional[int] = None
    pickup_time: Optional[float] = None
    dropoff_time: Optional[float] = None

    def __post_init__(self) -> None:
        if self.src == self.target:
            raise ValueError(f"CallRequest src ({self.src}) must differ from target ({self.target})")
        if self.time < 0:
            raise ValueError(f"CallRequest time ({self.time}) must be non-negative")
        if self.weight_kg <= 0:
            raise ValueError(f"CallRequest weight_kg ({self.weight_kg}) must be positive")

    @property
    def direction(self) -> Direction:
        """Return UP if target > src else DOWN."""
        return Direction.UP if self.target > self.src else Direction.DOWN

    @property
    def wait_time(self) -> Optional[float]:
        """Lobby/hall waiting time in seconds: pickup_time - call_time."""
        if self.pickup_time is None:
            return None
        return self.pickup_time - self.time

    @property
    def ride_time(self) -> Optional[float]:
        """In-cabin ride time in seconds: dropoff_time - pickup_time."""
        if self.pickup_time is None or self.dropoff_time is None:
            return None
        return self.dropoff_time - self.pickup_time

    @property
    def journey_time(self) -> Optional[float]:
        """Total door-to-door journey time in seconds: dropoff_time - call_time."""
        if self.dropoff_time is None:
            return None
        return self.dropoff_time - self.time

    def to_dict(self) -> dict:
        """Serialize request state to a plain dictionary."""
        return {
            "call_id": self.call_id,
            "time": round(self.time, 3),
            "src": self.src,
            "target": self.target,
            "weight_kg": round(self.weight_kg, 1),
            "elevator_id": self.elevator_id,
            "pickup_time": None if self.pickup_time is None else round(self.pickup_time, 3),
            "dropoff_time": None if self.dropoff_time is None else round(self.dropoff_time, 3),
        }


@dataclass(frozen=True)
class StopEvent:
    """Immutable log record emitted whenever an elevator makes a service stop."""

    time: float
    floor: int
    elevator_id: int
    event_type: str = "STOP"
    passengers_boarded: int = 0
    passengers_alighted: int = 0
    onboard_after: int = 0
    weight_after_kg: float = 0.0
    door_obstructed: bool = False


@dataclass
class SensorReadings:
    """Real-time cabin sensor telemetry packet for an elevator.

    Models shaft position encoder, tachometer speed, floor load-cell weight,
    infrared door curtain obstruction, tri-axial accelerometer vibration,
    and continuous door opening fraction [0.0, 1.0].
    """

    position_floor: float = 0.0
    speed_fps: float = 0.0
    weight_kg: float = 0.0
    load_ratio: float = 0.0
    door_obstructed: bool = False
    vibration_g: float = 0.02
    door_open_fraction: float = 0.0

    def to_dict(self) -> dict:
        """Serialize sensor telemetry for GUI and embedded protocol sync."""
        return {
            "position_floor": round(self.position_floor, 3),
            "speed_fps": round(self.speed_fps, 3),
            "weight_kg": round(self.weight_kg, 1),
            "load_ratio": round(self.load_ratio, 3),
            "door_obstructed": self.door_obstructed,
            "vibration_g": round(self.vibration_g, 3),
            "door_open_fraction": round(self.door_open_fraction, 3),
        }


@dataclass
class SimulationMetrics:
    """Aggregated performance KPIs from a completed simulation run."""

    scenario_name: str
    allocator_name: str
    total_requests: int
    completed_requests: int
    avg_wait_time: float
    median_wait_time: float
    p95_wait_time: float
    max_wait_time: float
    avg_ride_time: float
    avg_journey_time: float
    p95_journey_time: float
    total_stops: int
    total_floors_traveled: float
    door_obstructions: int
    sim_duration_sec: float
    wall_compute_ms: float = 0.0
    wait_times: list[float] = field(default_factory=list)
    journey_times: list[float] = field(default_factory=list)

    def to_dict(self) -> dict:
        """Return compact JSON-friendly KPI summary."""
        return {
            "scenario_name": self.scenario_name,
            "allocator_name": self.allocator_name,
            "total_requests": self.total_requests,
            "completed_requests": self.completed_requests,
            "avg_wait_time": round(self.avg_wait_time, 3),
            "median_wait_time": round(self.median_wait_time, 3),
            "p95_wait_time": round(self.p95_wait_time, 3),
            "max_wait_time": round(self.max_wait_time, 3),
            "avg_ride_time": round(self.avg_ride_time, 3),
            "avg_journey_time": round(self.avg_journey_time, 3),
            "p95_journey_time": round(self.p95_journey_time, 3),
            "total_stops": self.total_stops,
            "total_floors_traveled": round(self.total_floors_traveled, 2),
            "door_obstructions": self.door_obstructions,
            "sim_duration_sec": round(self.sim_duration_sec, 2),
            "wall_compute_ms": round(self.wall_compute_ms, 2),
        }
