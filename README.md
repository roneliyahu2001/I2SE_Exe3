# Smart Elevator Allocation System — End-to-End OOP/OOD & ESP32 HIL (`I2SE_Exe3`)

![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776ab?logo=python&logoColor=white)
![ESP32 C++](https://img.shields.io/badge/ESP32-WiFi%20%7C%20BLE%20GATT-e7352c?logo=espressif&logoColor=white)
![Tests](https://img.shields.io/badge/Tests-54%2F54%20Passing-22c55e?logo=pytest&logoColor=white)
![Architecture](https://img.shields.io/badge/OOD-SOLID%20%7C%20Strategy%20%7C%20Observer%20%7C%20Proxy-0ea5e9)

A complete, production-grade **Online Destination-Dispatch Smart Elevator Allocation System** built for *Introduction to Software Engineering (OOP/OOD) — Ex3*. The system spans formal optimization modeling, JSON-schema-validated simulation configurations, a Non-Homogeneous Poisson traffic generator with Fail-Fast validation, a realistic 5-state multi-sensor physics simulator, a live 60fps HTML5 Canvas visualization GUI with CSV export, an embedded **ESP32 C++ WiFi/BLE controller** (with MTU-safe persistent BLE state sync & PC Mock HIL server), 54 automated tests, and 4-allocator multi-scenario benchmarks.

---

## Key Benchmark Highlights

Across four realistic building scenarios (**Morning Up-Peak**, **Evening Down-Peak**, **Mixed Inter-Floor**, and a 25-floor **Skyscraper Stress Test**), our primary **`SmartDD-MCT`** allocator outperforms all three literature baselines (**`FCFS`**, **`NearestCar`**, and **`ScanLook`**) on every passenger and efficiency KPI:

- **32% – 80% lower average waiting time** vs. `FCFS`, `NearestCar`, and `ScanLook`
- **36% – 67% lower total door-to-door journey time**
- **5% – 16% fewer elevator service stops** (reducing peak motor current & brake wear)
- **50% – 84% lower 95th-percentile waiting time** — serving **100% of 454 stress-test passengers in under 47.7 seconds**

![Average Waiting Time and Journey Time Comparison](docs/images/wait_and_journey_comparison.png)

![Waiting Time Distribution and p95 Tail Latency](docs/images/wait_time_distribution.png)

> Full experimental tables, energy stop charts, and analytical conclusions are available in [docs/RESULTS.md](docs/RESULTS.md).

---

## Documentation Index

| Document | Scope |
| :--- | :--- |
| [docs/PROBLEM_DEFINITION.md](docs/PROBLEM_DEFINITION.md) | Formal mathematical definition, kinematics, cabin sensors, objectives, and hard invariants |
| [docs/HLD.md](docs/HLD.md) | End-to-end system architecture, subsystem boundaries, and Mermaid data-flow diagrams |
| [docs/LLD.md](docs/LLD.md) | SOLID/GoF patterns, Mermaid UML class & 5-state FSM diagrams, local & ESP32 sequence diagrams, and full public API |
| [docs/TESTING.md](docs/TESTING.md) | Four-layer testing pyramid covering unit, invariant, Fail-Fast CSV, GUI API, and WiFi/BLE ESP32 HIL tests |
| [docs/RESULTS.md](docs/RESULTS.md) | Complete 4-allocator benchmark tables, `matplotlib` charts, idle-parking/embedded analysis, and conclusion |
| [esp32/README.md](esp32/README.md) | ESP32 wiring, PlatformIO & Arduino IDE flashing, WiFi TCP JSON & compact BLE GATT protocol, and HIL usage |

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

### 3. Run Simulation & Export Dual-Format Required CSV Outputs

```bash
python main.py simulate -c config/default_building.json -a smart -o output
```

Supports allocators: `smart`, `scan_look`, `nearest`, `fcfs`, `esp32_wifi`, `esp32_ble`, `auto`.

To guarantee 100% compliance under every interpretation of Requirement #10, `OutputWriter` emits **both** output styles by default (pass `--no-combined` to skip the unified file):
1. **Dedicated Clean CSVs**:
   - `output/allocated_requests.csv` — `time,src,target,elevator_id`
   - `output/elevator_stops.csv` — `time,floor,elevator_id`
2. **Chronologically Interleaved Combined CSV** (`output/combined_simulation_output.csv` & alias `output/simulation_output.csv`):
   - `REQUEST,time,src,target,elevator_id` (preserving exact original request timestamp)
   - `STOP,time,floor,elevator_id`
3. **Companion Forensic Trace**:
   - `output/simulation_trace.csv` — boarding/alighting, load cell, vibration, and IR door obstruction events.

### 4. Launch Real-Time Interactive Web GUI

```bash
python main.py gui -c config/morning_up_peak.json -a smart --port 8080
```

Features animated elevator shafts, bi-parting doors, load-cell bars, floor waiting queues, live KPI sparkline, 1x–50x speed control, live scenario/allocator switching (`smart`, `scan_look`, `nearest`, `fcfs`, `esp32_wifi`, `esp32_ble`), manual **Inject Call (`src -> target`)**, and one-click **Export Simulation CSV**.

### 5. Run Hardware-in-the-Loop (ESP32 Mock Server or Real ESP32)

```bash
# Terminal 1 — Start the local Mock ESP32 TCP/JSON Server (exact ESP32 firmware wire protocol)
python main.py mock-esp32 --host 127.0.0.1 --port 8765

# Terminal 2 — Run the PC Simulator delegating online allocations over TCP to the ESP32
python main.py simulate -c config/default_building.json -a esp32_wifi


# Terminal 3 — Run on psychical ESP32 
.venv\Scripts\python.exe main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 172.20.10.2 --port 8080
```
For flashing and running on a physical **ESP32 DevKit** over **WiFi TCP** or **BLE GATT** (persistent session + `<120B` state sync), see [esp32/README.md](esp32/README.md).

### 6. Run Full Test Suite & Benchmarks

```bash
# Run all 54 unit, invariant, Fail-Fast CSV, GUI API, and WiFi/BLE ESP32 HIL tests
pytest -v

# Re-run all 4 scenario x 4 allocator benchmarks and regenerate charts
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
│   ├── README.md                    # Wiring, flashing, and WiFi/BLE wire-protocol guide
│   └── src/
│       ├── protocol.h               # Shared WiFi TCP & compact BLE GATT definitions
│       ├── allocator.h              # On-chip DD-MCT C++ allocator header
│       ├── allocator.cpp            # Zero-warning C++17 DD-MCT implementation with guards
│       └── main.cpp                 # ESP32 WiFi TCP JSON + NimBLE GATT server firmware
├── output/                          # Generated dual-format compliant CSV simulation outputs
├── scripts/
│   └── run_benchmarks.py            # 4-allocator x 4-scenario benchmark & chart pipeline
├── src/
│   ├── core/                        # Building, 5-state Elevator FSM/kinematics, Sensors, Config validator
│   ├── allocators/                  # Allocator ABC, Factory, SmartDD-MCT, ScanLook, NearestCar, FCFS, ESP32 WiFi/BLE
│   ├── generator/                   # NHPP Lewis-Shedler request generator with Fail-Fast CSV validation
│   ├── simulator/                   # Strict online Simulator, MetricsCollector, Dual-Format OutputWriter
│   ├── esp32_mock/                  # Faithful PC-side Mock ESP32 TCP/JSON server with input guards
│   └── gui/                         # Multithreaded HTTP server + HTML5 Canvas Live Control Center + CSV export
├── tests/                           # 54 automated pytest tests (unit, invariants, WiFi/BLE HIL, GUI)
├── main.py                          # Unified CLI entrypoint
├── pyproject.toml
└── requirements.txt
```
