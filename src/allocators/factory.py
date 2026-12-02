"""Factory for instantiating allocation strategies by name or configuration."""

from __future__ import annotations

from typing import Optional

from src.allocators.base import Allocator
from src.allocators.fcfs_allocator import FCFSAllocator
from src.allocators.nearest_car import NearestCarAllocator
from src.allocators.scan_look import ScanLookAllocator
from src.allocators.smart_dd import SmartDestinationDispatchAllocator
from src.core.config import SimulationConfig


class AllocatorFactory:
    """Centralized Factory Pattern for creating local or ESP32-backed allocators."""

    AVAILABLE_LOCAL = ("smart", "scan_look", "nearest", "fcfs")

    @classmethod
    def create(
        cls,
        name: str,
        config: Optional[SimulationConfig] = None,
    ) -> Allocator:
        """Create an Allocator instance by canonical name.

        Supported names:
            - "smart" / "smart_dd" / "dd_mct": SmartDestinationDispatchAllocator
            - "scan" / "scan_look" / "look": ScanLookAllocator
            - "nearest" / "nearest_car": NearestCarAllocator
            - "fcfs": FCFSAllocator
            - "esp32_wifi" / "wifi": ESP32WiFiAllocator
            - "esp32_ble" / "ble": ESP32BLEAllocator
        """
        key = name.strip().lower()
        if key in ("smart", "smart_dd", "dd_mct", "smartdd-mct"):
            return SmartDestinationDispatchAllocator()
        if key in ("scan", "scan_look", "look", "scanlook"):
            return ScanLookAllocator()
        if key in ("nearest", "nearest_car", "nearestcar"):
            return NearestCarAllocator()
        if key in ("fcfs", "fifo"):
            return FCFSAllocator()
        if key in ("esp32_wifi", "wifi"):
            from src.allocators.esp32_allocator import ESP32WiFiAllocator

            host = config.esp32.wifi_host if config else "127.0.0.1"
            port = config.esp32.wifi_port if config else 8765
            timeout_ms = config.esp32.timeout_ms if config else 1500
            return ESP32WiFiAllocator(host=host, port=port, timeout_ms=timeout_ms)
        if key in ("esp32_ble", "ble"):
            from src.allocators.esp32_allocator import ESP32BLEAllocator

            dev_name = config.esp32.ble_device_name if config else "SmartElevator-ESP32"
            timeout_ms = config.esp32.timeout_ms if config else 1500
            return ESP32BLEAllocator(device_name=dev_name, timeout_ms=timeout_ms)

        raise ValueError(
            f"Unknown allocator '{name}'. Expected one of: "
            "smart, scan_look, nearest, fcfs, esp32_wifi, esp32_ble"
        )
