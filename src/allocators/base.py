"""Abstract base Strategy interface for elevator allocation algorithms."""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Optional

from src.core.building import Building
from src.core.models import CallRequest


class Allocator(ABC):
    """Strategy interface for online destination-dispatch elevator allocators."""

    name: str = "BaseAllocator"

    def initialize(self, building: Building) -> None:
        """Optional one-time initialization hook invoked before simulation starts."""
        return None

    @abstractmethod
    def allocate(self, call: CallRequest, building: Building, current_time: float) -> int:
        """Select an eligible elevator ID for an online call revealed at `current_time`.

        Args:
            call: Newly arrived destination-dispatch request (src -> target).
            building: Current live building and elevator fleet state.
            current_time: Current simulation timestamp in seconds.

        Returns:
            The integer ID of the chosen eligible elevator.
        """

    def get_planned_route(self, elevator_id: int) -> Optional[list[int]]:
        """Optional optimized stop sequence produced by the latest allocation call."""
        return None

    def on_step(self, building: Building, current_time: float) -> None:
        """Optional per-step hook (e.g., adaptive idle parking / zoning)."""
        return None

    def get_detected_traffic_mode(self) -> str:
        """Return currently detected traffic regime (mixed / up_peak / down_peak)."""
        return "mixed"

    def get_telemetry(self) -> Optional[dict]:
        """Optional live hardware/remote allocator telemetry (e.g. RTT, fallback counters)."""
        return None

    def close(self) -> None:
        """Release any external resources (e.g., sockets, BLE sessions)."""
        return None
