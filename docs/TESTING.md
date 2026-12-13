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
| `tests/test_elevator_physics.py` | Unit | Exact kinematic travel timing (`start + dist/speed + stop`); 5-state FSM (`IDLE`, `MOVING`, `DOOR_OPENING`, `DOOR_OPEN`, `DOOR_CLOSING`); mid-flight deceleration timer reset; strict load-cell weight and passenger count limits; zero phantom door stops on full elevators; IR door-obstruction hold delay; continuous sensor bounds. |
| `tests/test_allocators.py` | Unit / Algo | `AllocatorFactory` dispatch (`fcfs`, `nearest`, `scan_look`, `smart`); zoned shaft eligibility; destination clustering; `DOOR_OPENING` cost estimation accuracy (no false +180s unserved penalty); zero-thrashing idle parking stability over 600s across `mixed`, `up_peak`, and `down_peak`; comparative dominance over all 3 baselines. |
| `tests/test_simulator_invariants_and_outputs.py` | Invariant & Contract | Executed across all 5 scenario configs × 4 allocators (20 combinations): 100% completion, causality ($t_{\text{call}} \le t_{\text{pick}} < t_{\text{drop}}$), capacity/weight safety, shaft boundaries, Fail-Fast validation on bad CSV/request loads (out-of-bounds floors, `src == target`, negative time, overweight passengers), zero future-call leakage, separate + combined (`REQUEST`/`STOP`) CSV compliance, live GUI `inject_call`. |
| `tests/test_esp32_hil_and_gui.py` | HIL & E2E | Spins up `MockESP32TCPServer` running `ESP32WiFiAllocator(allow_fallback=False)` asserting 100% fused single-RTT remote allocations; verifies transient timeout resilience (keeps TCP socket alive without reconnect churn and skips stale `seq` replies); verifies Reverse LAN Listener (`0.0.0.0`) accepting inbound physical ESP32 connections; end-to-end Mock BLE test exercising persistent single-connect `BleakClient`, `<120B` MTU-safe `I:`/`E:`/`S:`/`A:` frames, and live state sync; input guard tests rejecting `src == target` and `time < 0`; offline fallback tests; GUI HTTP API including `fcfs`/`esp32_ble` selectors, `allocator_telemetry`, and `/api/export` CSV download. |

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
