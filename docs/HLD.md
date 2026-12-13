# High-Level Design (HLD)

## 1. Architectural Vision

The **Smart Elevator Allocation System** is designed around a decoupled, modular, layered architecture that separates **physical building simulation**, **traffic generation**, **pluggable allocation intelligence**, **real-time visualization**, and **embedded hardware-in-the-loop (HIL) execution**.

Because the allocation engine sits behind a strict `Allocator` Strategy interface, the exact same simulator, test suite, and real-time GUI can seamlessly switch between:
- Local Python algorithms (`FCFSAllocator`, `NearestCarAllocator`, `ScanLookAllocator`, `SmartDestinationDispatchAllocator`)
- **Physical ESP32 Hardware-in-the-Loop** (`esp32_physical/` Arduino IDE sketch over 2.4 GHz WiFi Hotspot via direct `--esp32-host` or Reverse LAN Listener `0.0.0.0:8765`, plus PlatformIO WiFi/BLE in `esp32/`)
- **Digital ESP32 Execution** via either the compiled **Wokwi ESP32 Simulator** (`esp32/wokwi.toml`) or the pure-Python **Mock ESP32 Server** (`src/esp32_mock/`) implementing the exact same TCP/JSON wire protocol.

---

## 2. End-to-End System Architecture

```mermaid
flowchart TB
    subgraph ConfigLayer["1. Configuration & Data Layer"]
        Schema["JSON Schema\nconfig/simulation_schema.json"]
        Cfg["Scenario JSON Configs\ndefault / up_peak / down_peak /\nmixed / stress_test"]
        Gen["Time-Based Request Generator\nsrc/generator/request_generator.py"]
        ReqCSV["Input Requests CSV\ntime,src,target"]
        Schema -. validates .-> Cfg
        Cfg --> Gen
        Gen --> ReqCSV
    end

    subgraph SimCore["2. Simulation & Physics Core"]
        Sim["Discrete-Event / Time-Stepped\nSimulator Engine"]
        Bldg["Building & Elevator Fleet\nKinematics + State Machine"]
        Sensors["Cabin Sensor Suite\nPosition, Speed, Weight,\nDoor IR, Vibration"]
        Sim --> Bldg
        Bldg --> Sensors
        ReqCSV --> Sim
        Cfg --> Sim
    end

    subgraph AllocLayer["3. Pluggable Allocation Engine (Strategy Pattern)"]
        Iface["Allocator ABC\nallocate(call, building, now)"]
        Smart["SmartDestinationDispatchAllocator\n(DD-MCT + Grouping + Aging)"]
        Scan["ScanLookAllocator\n(Direction-Aware LOOK)"]
        Near["NearestCarAllocator\n(Distance/Load Baseline)"]
        Fcfs["FCFSAllocator\n(FIFO Dedicated Trips)"]
        WifiProxy["ESP32WiFiAllocator\n(TCP JSON Proxy)"]
        BleProxy["ESP32BLEAllocator\n(Persistent BLE GATT Proxy)"]

        Iface --> Smart
        Iface --> Scan
        Iface --> Near
        Iface --> Fcfs
        Iface --> WifiProxy
        Iface --> BleProxy
    end

    subgraph Embedded["4. ESP32 Subsystems (Digital & Physical)"]
        ESPPhys["Physical ESP32 Chip\nesp32_physical/ (Arduino IDE, mini_json.h)"]
        ESPDig["Digital Wokwi / PlatformIO ESP32\nesp32/ (WiFi TCP / NimBLE GATT)"]
        CppAlgo["On-Chip Smart DD-MCT\nC++ Allocator"]
        MockESP["Digital Python Mock ESP32\nsrc/esp32_mock/ (CI & Local HIL)"]
        ESPPhys --> CppAlgo
        ESPDig --> CppAlgo
    end

    subgraph Outputs["5. Visualization, Exporters & Analytics"]
        GUI["Real-Time Interactive Web GUI\nHTML5 Canvas + REST API + CSV Export"]
        AllocCSV["output/allocated_requests.csv\ntime,src,target,elevator_id"]
        StopsCSV["output/elevator_stops.csv\ntime,floor,elevator_id"]
        CombCSV["output/combined_simulation_output.csv\nREQUEST + STOP Chronological Stream"]
        TraceCSV["output/simulation_trace.csv\nDetailed Telemetry Log"]
        Bench["Benchmark & Chart Suite\nmatplotlib PNGs + RESULTS.md"]
    end

    Sim <-->|"Online Call, State & Telemetry"| Iface
    WifiProxy <-->|"Fused TCP JSON + seq\n(Direct or 0.0.0.0 Reverse LAN)"| ESPPhys
    WifiProxy <-.->|"Wokwi localhost:8765"| ESPDig
    WifiProxy <-.->|"Digital Mock Mode"| MockESP
    BleProxy <-->|"Compact BLE GATT (<120B)"| ESPDig

    Sim -->|"Observer Events"| GUI
    Sim --> AllocCSV
    Sim --> StopsCSV
    Sim --> CombCSV
    Sim --> TraceCSV
    Sim --> Bench
```

---

## 3. Subsystem Responsibilities

### 3.1 Configuration & Schema Validation (`src/core/config.py`, `config/`)
- Loads JSON scenario definitions and validates them against `config/simulation_schema.json` using `jsonschema` plus semantic invariants (e.g., `min_floor <= lobby_floor <= max_floor`, unique elevator IDs, `elevator.min_floor >= building.min_floor`).
- Produces immutable, strongly typed dataclass hierarchies (`SimulationConfig`, `BuildingConfig`, `ElevatorConfig`, `GeneratorConfig`, `SensorConfig`, `ESP32Config`).

### 3.2 Time-Based Request Auto-Generator (`src/generator/`)
- Generates realistic, chronologically sorted passenger arrival streams using a **Non-Homogeneous Poisson Process (NHPP)** driven by configurable base arrival rates and time-bounded `rush_hour_windows`.
- Supports 5 realistic traffic distributions: `up_peak`, `down_peak`, `mixed`, `interfloor`, and `stress`.
- Deterministic via explicit `random_seed` and exports strictly formatted `time,src,target` CSV files.

### 3.3 Building, Elevator Physics & Sensor Engine (`src/core/`, `src/simulator/`)
- Advances simulation time cleanly in fine time steps (`dt = 0.1s` default for real-time visualization and smooth sensor telemetry, or fast-forward batch mode).
- Implements an explicit 5-state **Elevator Finite State Machine (FSM)** matching `ElevatorState`: `IDLE` $\leftrightarrow$ `MOVING` (internally integrating start/acceleration, constant-speed cruise, and stop/deceleration phases) $\rightarrow$ `DOOR_OPENING` $\rightarrow$ `DOOR_OPEN` (boarding/alighting dwell) $\rightarrow$ `DOOR_CLOSING` (with infrared door-obstruction hold delay).
- Prevents phantom door stops when a cabin is at maximum passenger count or load-cell weight capacity and nobody is alighting.
- Continuously updates per-elevator `SensorReadings` (shaft encoder position, tachometer velocity, load-cell weight, door obstruction state, accelerometer vibration).
- Strictly enforces the **online constraint** and performs **Fail-Fast validation** on all incoming request streams before simulation starts.

### 3.4 Pluggable Allocation Engine (`src/allocators/`)
- Implements the **Strategy Pattern** via the `Allocator` abstract base class and a **Factory Pattern** (`AllocatorFactory`) for instantiating algorithms (`smart`, `scan_look`, `nearest`, `fcfs`, `esp32_wifi`, `esp32_ble`) from CLI/GUI/JSON config.
- Core algorithm (`SmartDestinationDispatchAllocator`) performs exact marginal total-journey-time insertion (`DD-MCT`) with destination clustering, anti-starvation aging, load feasibility checks, `DOOR_OPENING`/`DOOR_OPEN`-aware cost modeling, and thrashing-free adaptive idle parking.

### 3.5 Hardware-in-the-Loop (HIL) & ESP32 Subsystem (Digital & Physical)
- Uses the **Adapter / Proxy Pattern** (`ESP32WiFiAllocator`, `ESP32BLEAllocator`) so the simulator treats any digital or physical ESP32 identically to a local algorithm.
- **Three Drop-In ESP32 Targets**:
  1. **`src/esp32_mock/` (Digital Python Mock)**: Instant local TCP/JSON server (`python main.py mock-esp32`) for hardware-free demos and CI tests.
  2. **`esp32/` (Digital Wokwi + PlatformIO Firmware)**: Compiled C++17 firmware with `wokwi.toml`/`diagram.json` for Wokwi simulation (`localhost:8765`) as well as PlatformIO WiFi, BLE, and Dual builds.
  3. **`esp32_physical/` (Physical ESP32 Chip)**: Standalone zero-external-dependency Arduino IDE sketch (`esp32_physical.ino` + `mini_json.h`) deployed on the physical board over 2.4 GHz WiFi Hotspot with structured Serial COP diagnostics.
- **WiFi TCP JSON Protocol (Fused Fast Path)**:
  - `INIT` (once on connect/reconnect), **fused single-round-trip `ALLOCATE`** carrying a full compact fleet snapshot (`f,d,st,m,dt,rd,s,o,w` + `[src,target,time,weight]` tuples) and sequence ID `seq` to safely discard stale replies across transient timeouts (while remaining backward-compatible with standalone `STATE` and `PING`).
  - Supports both **direct outbound connections** (`--esp32-host <ESP32_IP>`) and **Reverse LAN Listener** mode (`0.0.0.0:8765` accepting inbound connections from a physical ESP32 dialing `SERVER_IP`).
- **BLE GATT Compact Protocol**: maintains a persistent `BleakClient` session with MTU 512 negotiation and `<120`-byte chunked frames (`I:`, `E:`, `S:`, `A:`).
- Exposes live hardware telemetry (`get_telemetry()` — remote OK count, fallback count, average/last RTT ms, on-chip `compute_us`, connection status) to both CLI summaries and the Web GUI header badge (`hilBadge`).

### 3.6 Real-Time Interactive GUI (`src/gui/`)
- Zero-build, dependency-free **Python HTTP + JSON state backend** (bound to `0.0.0.0` by default for LAN/Hotspot access) serving a crisp dark-mode **HTML5 Canvas** building dashboard.
- Renders elevator shafts, continuous cabin positions, animated sliding doors, live load-cell meters, direction indicators, destination badges, lobby waiting queues, live **ESP32 HIL telemetry badge** (`ESP32: X OK | Fallback: Y | RTT Zms`), and real-time KPI sparklines.
- Supports interactive Play/Pause, 1x–50x speed control, Reset, live algorithm switching (including `fcfs`, `esp32_wifi`, `esp32_ble`), `--esp32-host` override, scenario switching, manual real-time call injection (`src -> target`), and one-click **Export Simulation CSV**.

### 3.7 Output Exporter & Benchmark Analytics (`src/simulator/output_writer.py`, `scripts/run_benchmarks.py`)
- Emits dual-format compliant CSV deliverables:
  - Dedicated separate CSVs: `output/allocated_requests.csv` (`time,src,target,elevator_id`) and `output/elevator_stops.csv` (`time,floor,elevator_id`)
  - Chronologically interleaved unified CSV: `output/combined_simulation_output.csv` (and alias `output/simulation_output.csv`) with `REQUEST,time,src,target,elevator_id` and `STOP,time,floor,elevator_id` lines
  - Companion forensic trace: `output/simulation_trace.csv`
- Benchmarks all 4 allocators (`FCFS`, `NearestCar`, `ScanLook`, `SmartDD-MCT`) across all 4 scenario configs and renders publication-grade `matplotlib` charts.

---

## 4. Data Flow: Online Call Lifecycle

```mermaid
flowchart LR
    A["Request Arrival\n(time, src, target)"] --> B["Simulator Reveals Call\nat sim_time >= time"]
    B --> C["Allocator.allocate()\n(Local Python or ESP32)"]
    C --> D["Assigned elevator_id\nRecorded in allocated_requests.csv"]
    D --> E["Elevator Route Plan Updated\n(Pickup src -> Dropoff target)"]
    E --> F["Cabin Travels & Opens Doors\nLogged in elevator_stops.csv"]
    F --> G["Passenger Boards & Rides\nLoad Cell & Sensors Updated"]
    G --> H["Passenger Disembarks at target\nKPIs & Metrics Finalized"]
```
