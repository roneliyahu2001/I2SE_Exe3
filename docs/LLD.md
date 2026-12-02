# Low-Level Design (LLD)

## 1. Object-Oriented Design Principles & Patterns

The codebase adheres strictly to **SOLID** principles and classical **Gang-of-Four (GoF)** design patterns:

| Pattern | Where Applied | Engineering Purpose |
| :--- | :--- | :--- |
| **Strategy** | `Allocator` ABC $\rightarrow$ `NearestCarAllocator`, `ScanLookAllocator`, `SmartDestinationDispatchAllocator` | Swap allocation algorithms at runtime with zero simulator changes. |
| **Proxy / Adapter** | `ESP32WiFiAllocator`, `ESP32BLEAllocator` | Present remote ESP32 hardware over WiFi TCP / BLE GATT behind the exact `Allocator` interface. |
| **Factory** | `AllocatorFactory.create(...)` | Centralize allocator instantiation from CLI flags, GUI controls, or JSON configuration. |
| **State** | `ElevatorState` enum + FSM transition methods inside `Elevator` | Enforce clean, deterministic cabin physics transitions (`IDLE`, `MOVING`, `DOOR_OPENING`, `DOOR_OPEN`, `DOOR_CLOSING`). |
| **Observer** | `SimulationObserver` protocol (`MetricsCollector`, GUI telemetry stream) | Decouple physics execution from KPI aggregation, tracing, and live UI updates. |
| **Data Transfer Object (DTO)** | Frozen/slotted dataclasses (`CallRequest`, `StopEvent`, `SensorReadings`, `SimulationConfig`) | Guarantee type safety, immutability where appropriate, and clean JSON/CSV serialization. |

---

## 2. UML Class Diagram

```mermaid
classDiagram
    class SimulationConfig {
        +str scenario_name
        +BuildingConfig building
        +list~ElevatorConfig~ elevators
        +GeneratorConfig generator
        +SensorConfig sensors
        +ESP32Config esp32
        +from_json(path: Path) SimulationConfig
        +validate(data: dict) None
    }

    class CallRequest {
        +int call_id
        +float time
        +int src
        +int target
        +float weight_kg
        +Optional~int~ elevator_id
        +Optional~float~ pickup_time
        +Optional~float~ dropoff_time
        +direction() Direction
        +wait_time() Optional~float~
        +ride_time() Optional~float~
        +journey_time() Optional~float~
    }

    class StopEvent {
        +float time
        +int floor
        +int elevator_id
        +str event_type
        +int passengers_boarded
        +int passengers_alighted
        +int onboard_after
        +float weight_after_kg
    }

    class SensorReadings {
        +float position_floor
        +float speed_fps
        +float weight_kg
        +float load_ratio
        +bool door_obstructed
        +float vibration_g
        +float door_open_fraction
    }

    class ElevatorState {
        <<enumeration>>
        IDLE
        MOVING
        DOOR_OPENING
        DOOR_OPEN
        DOOR_CLOSING
    }

    class Direction {
        <<enumeration>>
        DOWN = -1
        IDLE = 0
        UP = 1
    }

    class Elevator {
        +ElevatorConfig config
        +float current_floor
        +ElevatorState state
        +Direction direction
        +list~int~ route_stops
        +list~CallRequest~ assigned_waiting
        +list~CallRequest~ onboard
        +SensorReadings sensors
        +can_serve(src: int, target: int) bool
        +can_board(call: CallRequest) bool
        +estimate_travel_time(from_f: float, to_f: int, moving: bool) float
        +assign_call(call: CallRequest, new_route: list~int~) None
        +step(now: float, dt: float, rng: Random, sensor_cfg: SensorConfig) list~StopEvent~
        +to_snapshot() dict
    }

    class Building {
        +BuildingConfig config
        +list~Elevator~ elevators
        +get_elevator(elevator_id: int) Elevator
        +eligible_elevators(src: int, target: int) list~Elevator~
        +is_valid_floor(floor: int) bool
        +to_snapshot() dict
    }

    class Allocator {
        <<abstract>>
        +str name
        +initialize(building: Building) None
        +allocate(call: CallRequest, building: Building, current_time: float) int
        +on_step(building: Building, current_time: float) None
        +close() None
    }

    class NearestCarAllocator {
        +allocate(call, building, current_time) int
    }

    class ScanLookAllocator {
        +allocate(call, building, current_time) int
    }

    class SmartDestinationDispatchAllocator {
        +float wait_weight
        +float grouping_bonus
        +float aging_factor
        +allocate(call, building, current_time) int
        +evaluate_insertion(elevator, call, current_time) tuple
        +optimize_route(elevator, call) list~int~
        +detect_traffic_mode(current_time) str
        +on_step(building, current_time) None
    }

    class ESP32WiFiAllocator {
        +str host
        +int port
        +int timeout_ms
        +Allocator fallback
        +initialize(building) None
        +allocate(call, building, current_time) int
        +close() None
    }

    class ESP32BLEAllocator {
        +str device_name
        +int timeout_ms
        +Allocator fallback
        +initialize(building) None
        +allocate(call, building, current_time) int
        +close() None
    }

    class RequestGenerator {
        +SimulationConfig config
        +generate() list~CallRequest~
        +save_csv(calls: list~CallRequest~, path: Path) None
        +load_csv(path: Path, sensor_cfg: SensorConfig) list~CallRequest~
    }

    class MetricsCollector {
        +list~CallRequest~ completed_calls
        +list~StopEvent~ stop_events
        +list~dict~ trace_rows
        +record_allocation(call: CallRequest, now: float) None
        +record_stop(event: StopEvent, elevator: Elevator) None
        +record_completion(call: CallRequest) None
        +summary() SimulationMetrics
    }

    class OutputWriter {
        +write_allocated_requests(calls: list~CallRequest~, path: Path) None
        +write_elevator_stops(stops: list~StopEvent~, path: Path) None
        +write_trace(trace_rows: list~dict~, path: Path) None
    }

    class Simulator {
        +SimulationConfig config
        +Building building
        +Allocator allocator
        +MetricsCollector metrics
        +float current_time
        +float dt
        +load_requests(calls: list~CallRequest~) None
        +inject_call(src: int, target: int) CallRequest
        +step() bool
        +run() SimulationResult
        +get_state_snapshot() dict
    }

    Building "1" *-- "1..*" Elevator
    Elevator "1" *-- "1" SensorReadings
    Elevator --> ElevatorState
    Elevator --> Direction
    Elevator "1" o-- "*" CallRequest
    Allocator <|-- NearestCarAllocator
    Allocator <|-- ScanLookAllocator
    Allocator <|-- SmartDestinationDispatchAllocator
    Allocator <|-- ESP32WiFiAllocator
    Allocator <|-- ESP32BLEAllocator
    Simulator "1" *-- "1" Building
    Simulator "1" --> "1" Allocator
    Simulator "1" *-- "1" MetricsCollector
    Simulator ..> OutputWriter
    Simulator ..> SimulationConfig
    RequestGenerator ..> SimulationConfig
    RequestGenerator ..> CallRequest
```

---

## 3. Sequence Diagrams

### 3.1 Local Online Allocation & Simulation Step Flow

```mermaid
sequenceDiagram
    participant Sim as Simulator
    participant Alloc as SmartDestinationDispatchAllocator
    participant Bldg as Building
    participant Elev as Elevator
    participant Met as MetricsCollector

    Sim->>Sim: Advance clock t = t + dt
    loop For each unrevealed call with call.time <= t
        Sim->>Alloc: allocate(call, building, t)
        Alloc->>Bldg: eligible_elevators(call.src, call.target)
        Bldg-->>Alloc: [E0, E1, E2, E3]
        loop For each candidate elevator e
            Alloc->>Alloc: evaluate_insertion(e, call, t)\n(simulate ETA + ΔJourney + grouping - aging)
        end
        Alloc-->>Sim: best_elevator_id
        Sim->>Elev: assign_call(call, optimized_route)
        Sim->>Met: record_allocation(call, t)
    end
    loop For each elevator e in building
        Sim->>Elev: step(t, dt, rng, sensor_cfg)
        Elev->>Elev: Update kinematics, FSM, load-cell, IR door sensor
        alt Stop completed / doors opened
            Elev-->>Sim: StopEvent(t, floor, e.id)
            Sim->>Met: record_stop(event, e)
        end
    end
    Sim->>Alloc: on_step(building, t) (idle parking / sectoring)
```

### 3.2 Hardware-in-the-Loop (PC Simulator $\leftrightarrow$ ESP32 WiFi/BLE) Flow

```mermaid
sequenceDiagram
    participant Sim as PC Simulator
    participant Proxy as ESP32WiFiAllocator / ESP32BLEAllocator
    participant Net as WiFi TCP / BLE GATT Link
    participant ESP as ESP32 C++ Firmware

    Note over Sim,ESP: Initialization Phase (once at startup)
    Sim->>Proxy: initialize(building)
    Proxy->>Net: {"cmd":"INIT","min_floor":-1,"max_floor":18,"elevators":[...]}
    Net->>ESP: Parse JSON & configure C++ SmartAllocator
    ESP-->>Net: {"status":"OK","elevators":4}
    Net-->>Proxy: ACK

    Note over Sim,ESP: Online Allocation Phase (per arriving call)
    Sim->>Proxy: allocate(call, building, t)
    Proxy->>Net: {"cmd":"STATE","time":t,"elevators":[pos,dir,load,stops...]}
    Net->>ESP: Sync live cabin states
    ESP-->>Net: {"status":"OK"}
    Proxy->>Net: {"cmd":"ALLOCATE","time":t,"src":0,"target":12,"weight_kg":75.0}
    Net->>ESP: Run C++ DD-MCT evaluation on ESP32 CPU
    ESP-->>Net: {"elevator_id":2,"estimated_wait":5.8,"compute_us":132}
    Net-->>Proxy: elevator_id = 2
    Proxy-->>Sim: return 2
```

---

## 4. Detailed Class & Public API Specification

### 4.1 `src/core/models.py`
- **`Direction(IntEnum)`**: `DOWN = -1`, `IDLE = 0`, `UP = 1`.
- **`ElevatorState(str, Enum)`**: `IDLE`, `MOVING`, `DOOR_OPENING`, `DOOR_OPEN`, `DOOR_CLOSING`.
- **`CallRequest`**:
  - Attributes: `call_id: int`, `time: float`, `src: int`, `target: int`, `weight_kg: float`, `elevator_id: Optional[int]`, `pickup_time: Optional[float]`, `dropoff_time: Optional[float]`.
  - `direction() -> Direction`: Returns `UP` if `target > src` else `DOWN`.
  - `wait_time() -> Optional[float]`: `pickup_time - time` if picked up.
  - `ride_time() -> Optional[float]`: `dropoff_time - pickup_time` if completed.
  - `journey_time() -> Optional[float]`: `dropoff_time - time` if completed.
- **`StopEvent`**:
  - Attributes: `time: float`, `floor: int`, `elevator_id: int`, `event_type: str`, `passengers_boarded: int`, `passengers_alighted: int`, `onboard_after: int`, `weight_after_kg: float`.
- **`SensorReadings`**:
  - Attributes: `position_floor: float`, `speed_fps: float`, `weight_kg: float`, `load_ratio: float`, `door_obstructed: bool`, `vibration_g: float`, `door_open_fraction: float`.

### 4.2 `src/core/config.py`
- **`SimulationConfig.from_json(path: Path) -> SimulationConfig`**: Loads JSON file, validates against `config/simulation_schema.json`, runs cross-field semantic checks, and returns typed config object.
- **`SimulationConfig.from_dict(data: dict) -> SimulationConfig`**: Validates and constructs from an in-memory dictionary.

### 4.3 `src/core/elevator.py`
- **`Elevator(config: ElevatorConfig)`**:
  - `can_serve(src: int, target: int) -> bool`: Verifies floor bounds `[min_floor, max_floor]`.
  - `can_board(call: CallRequest) -> bool`: Checks passenger count `< capacity_passengers` and `current_weight_kg + call.weight_kg <= max_weight_kg`.
  - `estimate_travel_time(from_floor: float, to_floor: int, already_moving: bool = False) -> float`: Computes kinematic movement duration using `start_time`, `speed`, `stop_time`.
  - `assign_call(call: CallRequest, route: Optional[list[int]] = None) -> None`: Registers a waiting passenger and applies the updated stop sequence (recomputing a coherent SCAN-ordered route if none provided).
  - `set_parking_target(floor: int) -> None`: Directs an idle elevator to reposition to a strategic lobby/zone floor.
  - `step(now: float, dt: float, rng: random.Random, sensor_cfg: SensorConfig) -> tuple[list[StopEvent], list[CallRequest]]`: Advances cabin kinematics, executes FSM transitions, handles boarding/alighting respecting weight/capacity limits, models door obstructions, updates `SensorReadings`, and returns newly emitted stop events and completed calls.
  - `to_snapshot() -> dict`: Serializes real-time state and sensor telemetry for GUI and ESP32 sync.

### 4.4 `src/core/building.py`
- **`Building(config: BuildingConfig, elevator_configs: list[ElevatorConfig])`**:
  - `get_elevator(elevator_id: int) -> Elevator`: O(1) lookup by ID.
  - `eligible_elevators(src: int, target: int) -> list[Elevator]`: Filters fleet to elevators serving both `src` and `target`.
  - `is_valid_floor(floor: int) -> bool`: Checks `min_floor <= floor <= max_floor`.
  - `to_snapshot() -> dict`: Full building + fleet snapshot.

### 4.5 `src/allocators/`
- **`Allocator` (ABC)**:
  - `initialize(building: Building) -> None`: Optional one-time setup hook.
  - `allocate(call: CallRequest, building: Building, current_time: float) -> int`: Abstract method returning chosen `elevator_id`.
  - `on_step(building: Building, current_time: float) -> None`: Optional periodic hook (e.g., idle parking).
  - `close() -> None`: Resource cleanup hook (sockets/BLE).
- **`NearestCarAllocator`**: Picks the eligible elevator minimizing distance + load penalty + direction mismatch penalty.
- **`ScanLookAllocator`**: Direction-aware LOOK/SCAN elevator selection favoring cars already sweeping past `src` in the same direction.
- **`SmartDestinationDispatchAllocator`**:
  - `allocate(call, building, current_time) -> int`: Evaluates every eligible elevator via `evaluate_insertion(...)` and assigns the cabin minimizing marginal total weighted journey time $\Delta C$.
  - `evaluate_insertion(elevator, call, current_time) -> tuple[float, list[int]]`: Clones the elevator's active stop plan, tests coherent pickup/dropoff insertions, simulates exact kinematic ETAs and capacity flow along the entire route, applies destination-grouping bonus (shared pickup/target floors) and anti-starvation aging penalty, and returns `(marginal_cost, optimal_route)`.
  - `detect_traffic_mode(current_time) -> str`: Rolling-window classifier identifying `up_peak`, `down_peak`, or `mixed` traffic to drive idle parking in `on_step(...)`.
- **`ESP32WiFiAllocator` & `ESP32BLEAllocator`**: Proxy allocators communicating with ESP32 firmware over TCP JSON or BLE GATT with automatic fallback.
- **`AllocatorFactory`**:
  - `create(name: str, config: Optional[SimulationConfig] = None) -> Allocator`.

### 4.6 `src/generator/request_generator.py`
- **`RequestGenerator(config: SimulationConfig)`**:
  - `generate() -> list[CallRequest]`: Generates NHPP request stream honoring `rush_hour_windows` and `traffic_pattern`.
  - `save_csv(calls: list[CallRequest], path: Path) -> None`: Writes strict `time,src,target` CSV.
  - `load_csv(path: Path, sensor_cfg: SensorConfig, seed: int = 42) -> list[CallRequest]`: Parses strict `time,src,target` CSV and assigns reproducible passenger weights.

### 4.7 `src/simulator/`
- **`Simulator(config: SimulationConfig, allocator: Allocator, dt: float = 0.1)`**:
  - `load_requests(calls: list[CallRequest]) -> None`: Loads chronologically sorted calls into the hidden arrival queue.
  - `inject_call(src: int, target: int) -> CallRequest`: Dynamically injects an online request at `current_time` (used by live GUI).
  - `step() -> bool`: Executes one time step (`dt`), revealing due calls, invoking `allocator.allocate`, stepping all elevators, and notifying `MetricsCollector`.
  - `run(max_extra_time: float = 600.0) -> SimulationResult`: Runs until all calls are revealed and completed.
  - `get_state_snapshot() -> dict`: Returns live JSON-serializable state for the GUI.
- **`OutputWriter`**:
  - `write_allocated_requests(calls, path)` $\rightarrow$ `time,src,target,elevator_id`
  - `write_elevator_stops(stops, path)` $\rightarrow$ `time,floor,elevator_id`
  - `write_trace(trace_rows, path)` $\rightarrow$ detailed sensor/event telemetry CSV
