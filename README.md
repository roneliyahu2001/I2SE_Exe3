# Smart Elevator Allocation System — End-to-End OOP/OOD & ESP32 HIL (`I2SE_Exe3`)

![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-3776ab?logo=python&logoColor=white)
![ESP32 C++](https://img.shields.io/badge/ESP32-Digital%20%7C%20Physical%20%7C%20BLE-e7352c?logo=espressif&logoColor=white)
![Tests](https://img.shields.io/badge/Tests-56%2F56%20Passing-22c55e?logo=pytest&logoColor=white)
![Architecture](https://img.shields.io/badge/OOD-SOLID%20%7C%20Strategy%20%7C%20Observer%20%7C%20Proxy-0ea5e9)

A complete, production-grade **Online Destination-Dispatch Smart Elevator Allocation System** built for *Introduction to Software Engineering (OOP/OOD) — Ex3*. The system combines formal optimization modeling, JSON-schema-validated simulation configurations, a Non-Homogeneous Poisson traffic generator with Fail-Fast validation, a 5-state multi-sensor physics simulator, a live 60fps HTML5 Canvas visualization GUI with live ESP32 telemetry & CSV export, **both Digital and Physical ESP32 Hardware-in-the-Loop (HIL)** execution, 56 automated tests, and 4-allocator multi-scenario benchmarks.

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

## ESP32 Modes Overview: Digital vs. Physical

This repository cleanly supports **both Digital and Physical ESP32** operation behind the exact same `Allocator` Strategy/Proxy interface (`esp32_wifi` / `esp32_ble`), using a fused single-round-trip TCP/JSON protocol with `seq` matching, live RTT/compute telemetry (`hilBadge` in GUI & summary in CLI), and automatic local fallback:

| Mode | Folder | What It Does | When to Use |
| :--- | :--- | :--- | :--- |
| **Digital — Python Mock Server** | [`src/esp32_mock/`](src/esp32_mock/README.md) | Pure-Python threaded TCP server (`main.py mock-esp32`) speaking the identical ESP32 wire protocol (`INIT`, `STATE`, fused `ALLOCATE`, `PING`). | Instant local HIL demos, grading without hardware, and automated CI tests (zero flashing/build required). |
| **Digital — Wokwi ESP32 Simulator** | [`esp32/`](esp32/README.md) | PlatformIO C++17 firmware (`src/main.cpp`) + `wokwi.toml` & `diagram.json` running the real compiled ESP32 binary in Wokwi (`localhost:8765`), plus PlatformIO WiFi/BLE/Dual builds. | Testing the real compiled ESP32 C++ binary & BLE/WiFi firmware digitally without a physical chip. |
| **Physical — Real ESP32 Chip** | [`esp32_physical/`](esp32_physical/README.md) | Standalone **Arduino IDE** sketch (`esp32_physical.ino` + built-in zero-dependency `mini_json.h`) flashed directly onto the physical ESP32 over a 2.4 GHz Hotspot, with Serial diagnostics, `LED_BUILTIN`, and dual inbound/outbound TCP bridge. | Running live allocations on the physical ESP32 hardware over WiFi. |

---

## Documentation Index

| Document | Scope |
| :--- | :--- |
| [docs/PROBLEM_DEFINITION.md](docs/PROBLEM_DEFINITION.md) | Formal mathematical definition, kinematics, cabin sensors, objectives, and hard invariants |
| [docs/HLD.md](docs/HLD.md) | End-to-end system architecture, Digital/Physical ESP32 topology, and Mermaid data-flow diagrams |
| [docs/LLD.md](docs/LLD.md) | SOLID/GoF patterns, Mermaid UML class & 5-state FSM diagrams, fused TCP & BLE sequence diagrams, and full public API |
| [docs/TESTING.md](docs/TESTING.md) | Four-layer testing pyramid covering 56 unit, invariant, Fail-Fast CSV, GUI API, and WiFi/BLE ESP32 HIL tests |
| [docs/RESULTS.md](docs/RESULTS.md) | Complete 4-allocator benchmark tables, `matplotlib` charts, idle-parking/embedded analysis, and conclusion |
| [esp32_physical/README.md](esp32_physical/README.md) | Physical ESP32 Arduino IDE sketch (zero external libraries), 2.4 GHz Hotspot setup, and live Serial diagnostics |
| [esp32/README.md](esp32/README.md) | Digital Wokwi ESP32 simulator (`wokwi.toml`/`diagram.json`), PlatformIO WiFi/BLE/Dual builds, and wire protocol reference |
| [src/esp32_mock/README.md](src/esp32_mock/README.md) | Pure-Python Digital Mock ESP32 TCP/JSON server for instant hardware-free HIL execution |

---

## Quick Start

### 1. Install Dependencies

```bash
# macOS / Linux
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# Windows (PowerShell / CMD)
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

### 2. Generate Time-Based Request CSV (`time,src,target`)

```bash
python main.py generate -c config/morning_up_peak.json -o data/requests/morning_up_peak.csv
```

### 3. Run Local Simulation & Export Required CSV Outputs

```bash
python main.py simulate -c config/default_building.json -a smart -o output
```

Supported allocators: `smart`, `scan_look`, `nearest`, `fcfs`, `esp32_wifi`, `esp32_ble`, `auto`.

To guarantee 100% compliance with Requirement #10, `OutputWriter` exports **both** output styles by default (pass `--no-combined` to skip the unified file):
1. **Dedicated Clean CSVs:**
   - `output/allocated_requests.csv` — `time,src,target,elevator_id`
   - `output/elevator_stops.csv` — `time,floor,elevator_id`
2. **Chronologically Interleaved Combined CSV** (`output/combined_simulation_output.csv` & alias `output/simulation_output.csv`):
   - `REQUEST,time,src,target,elevator_id` (preserving exact original request timestamp)
   - `STOP,time,floor,elevator_id`
3. **Companion Forensic Trace:**
   - `output/simulation_trace.csv` — boarding/alighting, load cell, vibration, and IR door obstruction telemetry.

### 4. Launch Real-Time Interactive Web GUI (Local Mode)

```bash
python main.py gui -c config/morning_up_peak.json -a smart --port 8080
```

Features animated elevator shafts, bi-parting doors, load-cell bars, floor waiting queues, live KPI sparkline, live **ESP32 HIL telemetry badge** (OK count, fallback count, RTT ms), 1x–50x speed control, live scenario/allocator switching, manual **Inject Call (`src -> target`)**, and one-click **Export Simulation CSV**.

---

### 5. Running with ESP32 — Digital vs. Physical

#### Option A1: Digital ESP32 via Python Mock Server (Fastest, Zero Hardware)
```bash
# Terminal 1 — Start the Digital Mock ESP32 TCP/JSON Server on port 8765
python main.py mock-esp32 --host 127.0.0.1 --port 8765

# Terminal 2 — Run CLI Simulation or Live Web GUI delegating allocations over TCP
python main.py simulate -c config/default_building.json -a esp32_wifi --esp32-host 127.0.0.1
# OR with live interactive GUI:
python main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 127.0.0.1 --port 8080
```

#### Option A2: Digital ESP32 via Wokwi Simulator (`esp32/`)
```bash
# 1. Build the C++ WiFi firmware with PlatformIO
cd esp32 && pio run -e esp32_wifi && cd ..

# 2. Launch Wokwi on esp32/ (loads wokwi.toml + diagram.json and forwards localhost:8765)
# 3. Connect the PC Simulator or Web GUI to Wokwi:
python main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 127.0.0.1 --port 8080
```

#### Option B: Physical ESP32 Chip (`esp32_physical/`)
1. Flash `esp32_physical/esp32_physical.ino` via **Arduino IDE** (no external libraries required — see [`esp32_physical/README.md`](esp32_physical/README.md)).
2. Connect your PC and ESP32 to the same 2.4 GHz WiFi / Personal Hotspot, read the printed `ESP32 Local IP` in the Serial Monitor (`115200` baud), and launch either:
   ```bash
   # Direct connection to the physical ESP32 IP (recommended):
   python main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 172.20.10.2 --port 8080

   # Or CLI batch run against the physical ESP32:
   python main.py simulate -c config/morning_up_peak.json -a esp32_wifi --esp32-host 172.20.10.2

   # Or Reverse LAN Listener mode (PC listens on 0.0.0.0:8765 while ESP32 dials SERVER_IP):
   python main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 0.0.0.0 --port 8080
   ```
   *(For BLE GATT mode on PlatformIO firmware, run with `-a esp32_ble` — see [`esp32/README.md`](esp32/README.md).)*

---

### 6. Run Full Test Suite & Benchmarks

```bash
# Run all 56 unit, invariant, Fail-Fast CSV, GUI API, and WiFi/BLE ESP32 HIL tests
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
├── esp32/                           # Digital Wokwi ESP32 & PlatformIO WiFi/BLE firmware
│   ├── README.md                    # Wokwi + PlatformIO build/protocol guide
│   ├── platformio.ini               # WiFi, BLE, and Dual-Mode build environments
│   ├── wokwi.toml                   # Wokwi firmware & localhost:8765 port-forwarding config
│   ├── diagram.json                 # Wokwi ESP32-DevKitC-v4 wiring diagram
│   └── src/
│       ├── protocol.h               # Shared WiFi TCP & compact BLE GATT definitions
│       ├── allocator.h              # On-chip DD-MCT C++ allocator header
│       ├── allocator.cpp            # Zero-warning C++17 DD-MCT implementation with guards
│       └── main.cpp                 # WiFi TCP JSON (fused ALLOCATE + seq) + NimBLE GATT firmware
├── esp32_physical/                  # Physical ESP32 Arduino IDE sketch (deployed on chip)
│   ├── README.md                    # Physical chip flashing & 2.4 GHz Hotspot run steps
│   ├── esp32_physical.ino           # Zero-external-lib Arduino sketch with Serial COP logger
│   ├── mini_json.h                  # Built-in lightweight JSON parser
│   ├── allocator.h / allocator.cpp  # Deterministic C++ SmartDD-MCT COP allocator
│   └── protocol.h                   # Shared TCP port (8765) & fixed SRAM buffers
├── output/                          # Generated dual-format compliant CSV simulation outputs
├── scripts/
│   └── run_benchmarks.py            # 4-allocator x 4-scenario benchmark & chart pipeline
├── src/
│   ├── core/                        # Building, 5-state Elevator FSM/kinematics, Sensors, Config validator
│   ├── allocators/                  # Allocator ABC, Factory, SmartDD-MCT, ScanLook, NearestCar, FCFS, ESP32 WiFi/BLE
│   ├── generator/                   # NHPP Lewis-Shedler request generator with Fail-Fast CSV validation
│   ├── simulator/                   # Strict online Simulator, MetricsCollector, Dual-Format OutputWriter
│   ├── esp32_mock/                  # Pure-Python Digital Mock ESP32 TCP/JSON server (+ README.md)
│   └── gui/                         # Multithreaded HTTP server + HTML5 Canvas GUI + ESP32 badge + CSV export
├── tests/                           # 56 automated pytest tests (unit, invariants, WiFi/BLE/Reverse HIL, GUI)
├── main.py                          # Unified CLI entrypoint (`generate`, `simulate`, `gui`, `mock-esp32`, `benchmark`)
├── pyproject.toml
└── requirements.txt
```
