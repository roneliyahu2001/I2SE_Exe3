# Testing Strategy & Verification Plan

## 1. Testing Pyramid Philosophy

To guarantee correctness, physical safety, algorithmic superiority, and embedded hardware interoperability, the system is verified across **four complementary testing layers**:

```mermaid
flowchart TB
    L4["Layer 4: Hardware-in-the-Loop (HIL) & Live GUI E2E\nPC Simulator <-> Mock ESP32 TCP Protocol & Web Dashboard API"]
    L3["Layer 3: Output Contract & Online-Strictness Tests\nStrict CSV Schemas & Zero-Lookahead Verification"]
    L2["Layer 2: System-Wide Physics Invariants & Property Tests\nCompleteness, Causality, Weight/Capacity Safety, Shaft Bounds"]
    L1["Layer 1: Fast Unit Tests\nJSON Schema, Request Generator, Kinematics FSM, Cabin Sensors, Allocators"]

    L4 --> L3 --> L2 --> L1
```

---

## 2. Test Modules & Coverage Matrix

| Test File | Layer | Key Verification Targets |
| :--- | :--- | :--- |
| `tests/test_config_and_generator.py` | Unit | All 5 JSON configs pass `simulation_schema.json`; negative tests reject invalid floor ranges, duplicate elevator IDs, bad rush windows; NHPP generator determinism via seed, `src != target`, servability, rush-hour surge density, CSV save/load round-trip. |
| `tests/test_elevator_physics.py` | Unit | Exact kinematic travel timing (`start + dist/speed + stop`); FSM state transitions; strict load-cell weight and passenger count limits; deferred passengers safely picked up on subsequent trip (zero stranding); IR door-obstruction hold delay; continuous sensor bounds. |
| `tests/test_allocators.py` | Unit / Algo | `AllocatorFactory` dispatch; `NearestCarAllocator`, `ScanLookAllocator`, `SmartDestinationDispatchAllocator`; zoned shaft eligibility; destination clustering behavior (passengers sharing a target floor grouped onto the same car); traffic-mode classifier (`up_peak`/`down_peak`/`mixed`). |
| `tests/test_simulator_invariants_and_outputs.py` | Invariant & Contract | Executed across all scenario configs: 100% call completion, causality ($t_{\text{call}} \le t_{\text{pick}} < t_{\text{drop}}$), capacity/weight limits never violated, shaft boundaries never breached, zero future-call leakage (strict online equivalence), exact `allocated_requests.csv` (`time,src,target,elevator_id`) and `elevator_stops.csv` (`time,floor,elevator_id`) schema compliance, live GUI `inject_call`. |
| `tests/test_esp32_hil_and_gui.py` | HIL & E2E | Spins up `MockESP32TCPServer` speaking the exact ESP32 C++ wire protocol (`INIT`, `STATE`, `ALLOCATE`), runs a full simulation via `ESP32WiFiAllocator(allow_fallback=False)` asserting 100% remote allocations and zero protocol errors; verifies graceful local fallback when hardware is offline; validates `ESP32BLEAllocator` fallback; exercises live GUI HTTP API endpoints. |

---

## 3. Running the Automated Test Suite

```bash
# Run full test suite with verbose output
pytest -v

# Run a specific layer
pytest tests/test_simulator_invariants_and_outputs.py -v
pytest tests/test_esp32_hil_and_gui.py -v
```

### C++ Firmware Static Verification
The embedded C++ allocator (`esp32/src/allocator.cpp`) has zero Arduino runtime dependencies and is independently syntax/warning-checked on host toolchains:

```bash
c++ -std=c++17 -Wall -Wextra -c esp32/src/allocator.cpp -o /tmp/esp32_allocator.o
```
