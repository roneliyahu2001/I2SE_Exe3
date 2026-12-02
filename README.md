# Smart Elevator Allocation System — End-to-End OOP/OOD & ESP32 HIL (`I2SE_Exe3`)

![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776ab?logo=python&logoColor=white)
![ESP32 C++](https://img.shields.io/badge/ESP32-WiFi%20%7C%20BLE%20GATT-e7352c?logo=espressif&logoColor=white)
![Tests](https://img.shields.io/badge/Tests-40%2F40%20Passing-22c55e?logo=pytest&logoColor=white)
![Architecture](https://img.shields.io/badge/OOD-SOLID%20%7C%20Strategy%20%7C%20Observer%20%7C%20Proxy-0ea5e9)

A complete, production-grade **Online Destination-Dispatch Smart Elevator Allocation System** built for *Introduction to Software Engineering (OOP/OOD) — Ex3*. The system spans formal optimization modeling, JSON-schema-validated simulation configurations, a Non-Homogeneous Poisson traffic generator, a realistic multi-sensor physics simulator, a live 60fps HTML5 Canvas visualization GUI, an embedded **ESP32 C++ WiFi/BLE controller** with a PC Mock HIL server, automated invariant testing, and quantitative multi-scenario benchmarking.

---

## Key Benchmark Highlights

Across four realistic building scenarios (**Morning Up-Peak**, **Evening Down-Peak**, **Mixed Inter-Floor**, and a 25-floor **Skyscraper Stress Test**), our primary **`SmartDD-MCT`** allocator delivers:

- **32% – 85% lower average waiting time** vs. `NearestCar` and `ScanLook` baselines
- **22% – 77% lower total door-to-door journey time**
- **9% – 37% fewer elevator service stops** (reducing peak motor current & mechanical wear)
- **45% – 91% reduction in 95th-percentile waiting time** (eliminating rush-hour starvation)

![Average Waiting Time and Journey Time Comparison](docs/images/wait_and_journey_comparison.png)

![Waiting Time Distribution and p95 Tail Latency](docs/images/wait_time_distribution.png)

> Full experimental tables, energy stop charts, and analytical conclusions are available in [docs/RESULTS.md](docs/RESULTS.md).

---

## Documentation Index

| Document | Scope |
| :--- | :--- |
| [docs/PROBLEM_DEFINITION.md](docs/PROBLEM_DEFINITION.md) | Formal mathematical definition, kinematics, cabin sensors, objectives, and hard invariants |
| [docs/HLD.md](docs/HLD.md) | End-to-end system architecture, subsystem boundaries, and Mermaid data-flow diagrams |
| [docs/LLD.md](docs/LLD.md) | SOLID/GoF patterns, Mermaid UML class diagram, local & ESP32 sequence diagrams, and full public API |
| [docs/TESTING.md](docs/TESTING.md) | Four-layer testing pyramid covering unit, invariant, CSV contract, GUI API, and ESP32 HIL tests |
| [docs/RESULTS.md](docs/RESULTS.md) | Complete benchmark tables, `matplotlib` charts, embedded latency analysis, and conclusion |
| [esp32/README.md](esp32/README.md) | ESP32 wiring, PlatformIO & Arduino IDE flashing, WiFi TCP / BLE GATT protocol, and HIL usage |

---

## Quick Start

### 1. Install Dependencies

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

### 2. Generate Time-Based Request CSV (`time,src,target`)

```bash
python main.py generate -c config/morning_up_peak.json -o data/requests/morning_up_peak.csv
```

### 3. Run Simulation & Export Required CSV Outputs

```bash
python main.py simulate -c config/default_building.json -a smart -o output
```

This strictly produces:
- `output/allocated_requests.csv` — `time,src,target,elevator_id`
- `output/elevator_stops.csv` — `time,floor,elevator_id`
- `output/simulation_trace.csv` — detailed companion telemetry (boarding/alighting, weight cell, vibration, door IR obstruction)

### 4. Launch Real-Time Interactive Web GUI

```bash
python main.py gui -c config/morning_up_peak.json -a smart --port 8080
```

Features animated elevator shafts, bi-parting doors, load-cell bars, floor waiting queues, live KPI sparkline, 1x–50x speed control, live scenario/allocator switching, and manual **Inject Call (`src -> target`)** testing.

### 5. Run Hardware-in-the-Loop (ESP32 Mock Server or Real ESP32)

```bash
# Terminal 1 — Start the local Mock ESP32 TCP/JSON Server (exact ESP32 firmware wire protocol)
python main.py mock-esp32 --host 127.0.0.1 --port 8765

# Terminal 2 — Run the PC Simulator delegating online allocations over TCP to the ESP32
python main.py simulate -c config/default_building.json -a esp32_wifi
```

For flashing and running on a physical **ESP32 DevKit** over **WiFi TCP** or **BLE GATT**, see [esp32/README.md](esp32/README.md).

### 6. Run Full Test Suite & Benchmarks

```bash
# Run all 40 unit, invariant, CSV compliance, GUI API, and ESP32 HIL tests
pytest -v

# Re-run all 4 scenario benchmarks and regenerate charts
python scripts/run_benchmarks.py
```

---

## Project Structure

```text
I2SE_Exe3/
├── config/
│   ├── simulation_schema.json       # JSON Schema (Draft 2020-12)
│   ├── default_building.json        # 17-floor balanced mixed-traffic tower
│   ├── morning_up_peak.json         # 20-floor morning lobby surge scenario
│   ├── evening_down_peak.json       # 20-floor evening departure wave
│   ├── mixed_interfloor.json        # Midday lunch & inter-floor meetings
│   └── stress_test.json             # 25-floor, 5-car heterogeneous skyscraper stress test
├── data/requests/                   # Generated strict `time,src,target` request datasets
├── docs/
│   ├── PROBLEM_DEFINITION.md
│   ├── HLD.md
│   ├── LLD.md
│   ├── TESTING.md
│   ├── RESULTS.md
│   ├── benchmark_results.json
│   └── images/                      # Publication-quality matplotlib charts
├── esp32/
│   ├── platformio.ini               # WiFi, BLE, and Dual-Mode build environments
│   ├── README.md                    # Wiring, flashing, and wire-protocol guide
│   └── src/
│       ├── protocol.h               # Shared WiFi TCP & BLE GATT UUID/command constants
│       ├── allocator.h              # On-chip DD-MCT C++ allocator header
│       ├── allocator.cpp            # Zero-warning C++17 DD-MCT implementation
│       └── main.cpp                 # ESP32 WiFi TCP JSON + NimBLE GATT server firmware
├── output/                          # Generated compliant CSV simulation outputs
├── scripts/
│   └── run_benchmarks.py            # Multi-scenario benchmark & chart pipeline
├── src/
│   ├── core/                        # Building, Elevator FSM/kinematics, Sensors, Config validator
│   ├── allocators/                  # Allocator ABC, Factory, SmartDD-MCT, ScanLook, NearestCar, ESP32 WiFi/BLE
│   ├── generator/                   # NHPP Lewis-Shedler time-based request generator
│   ├── simulator/                   # Strict online Simulator, MetricsCollector, OutputWriter
│   ├── esp32_mock/                  # Faithful PC-side Mock ESP32 TCP/JSON server
│   └── gui/                         # Multithreaded HTTP server + HTML5 Canvas Live Control Center
├── tests/                           # 40 automated pytest tests (unit, invariants, HIL, GUI)
├── main.py                          # Unified CLI entrypoint
├── pyproject.toml
└── requirements.txt
```
