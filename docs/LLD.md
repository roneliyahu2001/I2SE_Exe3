# Low-Level Design (LLD)

## 1. Object-Oriented Design Principles & Patterns

The codebase adheres strictly to **SOLID** principles and classical **Gang-of-Four (GoF)** design patterns:

| Pattern | Where Applied | Engineering Purpose |
| :--- | :--- | :--- |
| **Strategy** | `Allocator` ABC $\rightarrow$ `FCFSAllocator`, `NearestCarAllocator`, `ScanLookAllocator`, `SmartDestinationDispatchAllocator` | Swap allocation algorithms at runtime with zero simulator changes. |
| **Proxy / Adapter** | `ESP32WiFiAllocator`, `ESP32BLEAllocator` | Present remote ESP32 hardware over WiFi TCP / persistent BLE GATT behind the exact `Allocator` interface. |
| **Factory** | `AllocatorFactory.create(...)` | Centralize allocator instantiation from CLI flags, GUI controls, or JSON configuration. |
| **State** | `ElevatorState` enum (`IDLE`, `MOVING`, `DOOR_OPENING`, `DOOR_OPEN`, `DOOR_CLOSING`) + FSM transitions in `Elevator` | Enforce clean, deterministic cabin physics transitions with zero phantom door stops. |
| **Observer** | `SimulationObserver` protocol (`MetricsCollector`, GUI telemetry stream) | Decouple physics execution from KPI aggregation, tracing, and live UI updates. |
| **Data Transfer Object (DTO)** | Dataclasses (`CallRequest`, `StopEvent`, `SensorReadings`, `SimulationConfig`) | Guarantee type safety, validation, and clean JSON/CSV serialization. |

---

## 2. UML Class Diagram

```mermaid
classDiagram
    class SimulationConfig {
        +str scenario_name
        +BuildingConfig building
        +tuple~ElevatorConfig~ elevators
        +GeneratorConfig generator
        +SensorConfig sensors
        +ESP32Config esp32
        +from_json(path: Path) SimulationConfig
        +from_dict(data: dict) SimulationConfig
        +validate_dict(data: dict) None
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
        +Direction direction «property»
        +Optional~float~ wait_time «property»
        +Optional~float~ ride_time «property»
        +Optional~float~ journey_time «property»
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
        +bool door_obstructed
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
        +float door_open_dwell_time
        +float current_floor
        +ElevatorState state
        +Direction direction
        +list~int~ route_stops
        +list~CallRequest~ assigned_waiting
        +list~CallRequest~ onboard
        +SensorReadings sensors
        +can_serve(src: int, target: int) bool
        +can_board(call: CallRequest) bool
        +estimate_travel_time(from_floor: float, to_floor: float, already_moving: bool) float
        +remaining_door_time() float
        +assign_call(call: CallRequest, planned_route: Optional~list~int~~) None
        +set_parking_target(floor: int) None
        +step(now: float, dt: float, rng: Random, sensor_cfg: SensorConfig) tuple~list~StopEvent~, list~CallRequest~~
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
        +get_planned_route(elevator_id: int) Optional~list~int~~
        +on_step(building: Building, current_time: float) None
        +get_telemetry() Optional~dict~
        +close() None
    }

    class FCFSAllocator {
        +allocate(call, building, current_time) int
        +get_planned_route(elevator_id) Optional~list~int~~
    }

    class NearestCarAllocator {
        +allocate(call, building, current_time) int
    }

    class ScanLookAllocator {
        +allocate(call, building, current_time) int
    }

    class SmartDestinationDispatchAllocator {
        +float wait_weight
        +float journey_weight
        +float stop_penalty
        +float grouping_bonus
        +float near_grouping_bonus
        +float aging_threshold_sec
        +float aging_weight
        +allocate(call, building, current_time) int
        +evaluate_insertion(elev, call, building, current_time, eligible_count, elev_rank_idx) tuple~float, list~int~~
        -_generate_candidate_routes(elev, call) list~list~int~~
        -_simulate_route_cost(elev, route, onboard, waiting, current_time) float
        +detect_traffic_mode(building, current_time) str
        +on_step(building, current_time) None
    }

    class ESP32WiFiAllocator {
        +str host
        +int port
        +float timeout_sec
        +Allocator fallback
        +initialize(building) None
        +allocate(call, building, current_time) int
        +get_telemetry() dict
        +close() None
    }

    class ESP32BLEAllocator {
        +str device_name
        +float timeout_sec
        +Allocator fallback
        +initialize(building) None
        +allocate(call, building, current_time) int
        +close() None
    }

    class RequestGenerator {
        +SimulationConfig config
        +generate() list~CallRequest~
        +save_csv(calls: list~CallRequest~, path: Path) Path
        +load_csv(path: Path, sensor_cfg: Optional~SensorConfig~, seed: int, config: Optional~SimulationConfig~) list~CallRequest~
    }

    class MetricsCollector {
        +list~CallRequest~ allocated_calls
        +list~CallRequest~ completed_calls
        +list~StopEvent~ stop_events
        +list~dict~ trace_rows
        +record_allocation(call: CallRequest, now: float) None
        +record_stop(event: StopEvent, elevator: Elevator) None
        +record_completion(call: CallRequest) None
        +summary(building: Building, sim_duration_sec: float, wall_compute_ms: float) SimulationMetrics
    }

    class OutputWriter {
        +write_allocated_requests(calls: list~CallRequest~, path: Path) Path
        +write_elevator_stops(stops: list~StopEvent~, path: Path) Path
        +write_combined_output(calls: list~CallRequest~, stops: list~StopEvent~, path: Path, alias_path: Optional~Path~) Path
        +format_combined_csv_text(calls: list~CallRequest~, stops: list~StopEvent~) str
        +write_trace(trace_rows: list~dict~, path: Path) Path
    }

    class Simulator {
        +SimulationConfig config
        +Building building
        +Allocator allocator
        +MetricsCollector metrics
        +float current_time
        +float dt
        +load_requests(calls: list~CallRequest~) None
        +inject_call(src: int, target: int, weight_kg: Optional~float~) CallRequest
        +step() bool
        +run(max_extra_time: float = 900.0) SimulationResult
        +get_state_snapshot() dict
    }

    Building "1" *-- "1..*" Elevator
    Elevator "1" *-- "1" SensorReadings
    Elevator --> ElevatorState
    Elevator --> Direction
    Elevator "1" o-- "*" CallRequest
    Allocator <|-- FCFSAllocator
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

## 3. Elevator Finite State Machine (Exact 5-State Model)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> MOVING : next_stop != current_floor
    IDLE --> DOOR_OPENING : next_stop == current_floor && _has_service_at_floor()
    MOVING --> DOOR_OPENING : arrived & decelerated && _has_service_at_floor()
    MOVING --> IDLE : arrived (parking move or full-cabin skip with no stops)
    MOVING --> MOVING : mid-flight target update in same direction (resets deceleration timer)
    DOOR_OPENING --> DOOR_OPEN : open_time elapsed (alight + board + emit StopEvent)
    DOOR_OPEN --> DOOR_CLOSING : door_open_dwell_time elapsed (+ IR obstruction delay if tripped)
    DOOR_CLOSING --> DOOR_OPENING : new serviceable call at same floor
    DOOR_CLOSING --> MOVING : close_time elapsed && route_stops non-empty
    DOOR_CLOSING --> IDLE : close_time elapsed && route_stops empty
```

---

## 4. Sequence Diagrams

### 4.1 Local Online Allocation & Simulation Step Flow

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
            Alloc->>Alloc: evaluate_insertion(e, call, building, t, n_elig, rank)\n(exact ETA + DOOR_OPENING awareness + ΔJourney + grouping - aging)
        end
        Alloc-->>Sim: best_elevator_id
        Sim->>Elev: assign_call(call, planned_route)
        Sim->>Met: record_allocation(call, t)
    end
    loop For each elevator e in building
        Sim->>Elev: step(t, dt, rng, sensor_cfg)
        Elev->>Elev: Update kinematics, 5-state FSM, load-cell, IR door sensor
        alt Stop completed / doors opened
            Elev-->>Sim: (stop_events, completed_calls)
            Sim->>Met: record_stop(event, e) & record_completion(call)
        end
    end
    Sim->>Alloc: on_step(building, t) (thrashing-free fleet-zone idle parking)
```

### 4.2 Hardware-in-the-Loop (PC Simulator $\leftrightarrow$ ESP32 WiFi TCP & BLE GATT) Flow

```mermaid
sequenceDiagram
    participant Sim as PC Simulator
    participant Proxy as ESP32WiFiAllocator / ESP32BLEAllocator
    participant Link as WiFi TCP JSON / Persistent BLE GATT
    participant ESP as ESP32 C++ Firmware

    Note over Sim,ESP: Initialization Phase (once at startup)
    Sim->>Proxy: initialize(building)
    alt WiFi TCP Mode
        Proxy->>Link: {"cmd":"INIT","min_floor":-1,"max_floor":18,"elevators":[...]}
        Link->>ESP: Configure SmartElevatorAllocator
        ESP-->>Proxy: {"status":"OK","elevators":4}
    else BLE GATT Mode (MTU 512 + <120B chunked frames)
        Proxy->>Link: I:-1,18,0  then  E:0,...  E:1,... (persistent BleakClient)
        Link->>ESP: resetBuilding() + upsertElevator()
        ESP-->>Proxy: OK,I  /  OK,E
    end

    Note over Sim,ESP: Online Allocation Phase (per arriving call)
    Sim->>Proxy: allocate(call, building, t)
    alt WiFi TCP Mode (Fused Single-RTT + seq)
        Proxy->>Link: {"cmd":"ALLOCATE","seq":2,"time":t,"src":0,"target":12,"weight_kg":75.0,"elevators":[{"id":0,"f":3.2,"d":1,"st":1,"m":1,"dt":0.0,"rd":0.0,"s":[5],"o":[...],"w":[...]}]}
        ESP-->>Proxy: {"seq":2,"status":"OK","elevator_id":2,"estimated_wait":5.8,"compute_us":132,"route":[0,12]}
    else BLE GATT Mode
        Proxy->>Link: S:0,32,1,1,2,5/10;1,0,0,0,0,-;... (<120B)
        ESP-->>Proxy: OK,S
        Proxy->>Link: A:42,0,12,15.50
        ESP-->>Proxy: 2,5.80,132
    end
    Proxy-->>Sim: return 2
```

---

## 5. Detailed Class & Public API Specification

### 5.1 `src/core/models.py`
- **`Direction(IntEnum)`**: `DOWN = -1`, `IDLE = 0`, `UP = 1`.
- **`ElevatorState(str, Enum)`**: `IDLE`, `MOVING`, `DOOR_OPENING`, `DOOR_OPEN`, `DOOR_CLOSING`.
- **`CallRequest`**:
  - Attributes: `call_id: int`, `time: float`, `src: int`, `target: int`, `weight_kg: float`, `elevator_id: Optional[int]`, `pickup_time: Optional[float]`, `dropoff_time: Optional[float]`.
  - `@property direction -> Direction`: Returns `UP` if `target > src` else `DOWN`.
  - `@property wait_time -> Optional[float]`: `pickup_time - time` if picked up.
  - `@property ride_time -> Optional[float]`: `dropoff_time - pickup_time` if completed.
  - `@property journey_time -> Optional[float]`: `dropoff_time - time` if completed.
- **`StopEvent`**: Frozen dataclass (`time`, `floor`, `elevator_id`, `event_type`, `passengers_boarded`, `passengers_alighted`, `onboard_after`, `weight_after_kg`, `door_obstructed`).
- **`SensorReadings`**: Dataclass (`position_floor`, `speed_fps`, `weight_kg`, `load_ratio`, `door_obstructed`, `vibration_g`, `door_open_fraction`).

### 5.2 `src/core/config.py`
- **`SimulationConfig.validate_dict(data: dict, schema_path: Path = DEFAULT_SCHEMA_PATH) -> None`**: Validates JSON schema and cross-field semantic invariants.
- **`SimulationConfig.from_dict(data: dict, schema_path: Path = DEFAULT_SCHEMA_PATH) -> SimulationConfig`**: Validates and constructs typed config.
- **`SimulationConfig.from_json(path: str | Path, schema_path: Path = DEFAULT_SCHEMA_PATH) -> SimulationConfig`**: Loads, validates, and constructs config from disk.

### 5.3 `src/core/elevator.py`
- **`Elevator(config: ElevatorConfig, door_open_dwell_time: float = 0.2)`**:
  - `can_serve(src: int, target: int) -> bool`: Verifies shaft range `[min_floor, max_floor]`.
  - `can_board(call: CallRequest) -> bool`: Checks passenger count `< capacity_passengers` and `current_weight_kg + call.weight_kg <= max_weight_kg`.
  - `estimate_travel_time(from_floor: float, to_floor: float, already_moving: bool = False) -> float`: Computes kinematic movement duration.
  - `remaining_door_time() -> float`: Remaining seconds before cabin departs its current door cycle (`DOOR_OPENING`, `DOOR_OPEN`, `DOOR_CLOSING`).
  - `assign_call(call: CallRequest, planned_route: Optional[list[int]] = None) -> None`: Assigns call and applies sanitized route (prioritizing dropoffs before unboardable waiting pickups).
  - `set_parking_target(floor: int) -> None`: Directs an idle elevator to reposition silently without a door cycle.
  - `step(now: float, dt: float, rng: random.Random, sensor_cfg: SensorConfig) -> tuple[list[StopEvent], list[CallRequest]]`: Advances kinematics, 5-state FSM, boarding/alighting, IR door obstruction, and sensor telemetry; prevents phantom stops on full cabins and resets deceleration timer when `_active_target` extends mid-flight.
  - `to_snapshot() -> dict`: Serializes live state and sensors for GUI and ESP32 sync.

### 5.4 `src/core/building.py`
- **`Building(config: BuildingConfig, elevator_configs: Sequence[ElevatorConfig])`**:
  - `get_elevator(elevator_id: int) -> Elevator`
  - `eligible_elevators(src: int, target: int) -> list[Elevator]`
  - `is_valid_floor(floor: int) -> bool`
  - `to_snapshot() -> dict`

### 5.5 `src/allocators/`
- **`Allocator` (ABC)**: `initialize(building)`, `allocate(call, building, current_time) -> int`, `get_planned_route(elevator_id) -> Optional[list[int]]`, `on_step(building, current_time)`, `get_telemetry() -> Optional[dict]`, `close()`.
- **`FCFSAllocator`**: First-Come, First-Served baseline picking earliest available car and appending `[src, target]` strictly at tail (no ride-sharing).
- **`NearestCarAllocator`**: Distance + queue + load + direction heuristic.
- **`ScanLookAllocator`**: Direction-aware LOOK/SCAN sweep ETA heuristic.
- **`SmartDestinationDispatchAllocator`**:
  - Configurable parameters: `wait_weight`, `journey_weight`, `stop_penalty`, `grouping_bonus`, `near_grouping_bonus`, `aging_threshold_sec`, `aging_weight`, `idle_park_delay_sec`, `enable_idle_parking`.
  - `allocate(call: CallRequest, building: Building, current_time: float) -> int`
  - `evaluate_insertion(elev: Elevator, call: CallRequest, building: Building, current_time: float, eligible_count: int, elev_rank_idx: int) -> tuple[float, list[int]]`
  - `_generate_candidate_routes(elev: Elevator, call: CallRequest) -> list[list[int]]`
  - `_simulate_route_cost(elev: Elevator, route: list[int], onboard: list[CallRequest], waiting: list[CallRequest], current_time: float) -> float` (handles active `DOOR_OPENING` & `DOOR_OPEN` cycles accurately)
  - `detect_traffic_mode(building: Building, current_time: float) -> str`
  - `on_step(building: Building, current_time: float) -> None` (fixed-fleet-index thrashing-free idle parking)
- **`ESP32WiFiAllocator`**: Persistent TCP JSON proxy supporting fused single-RTT `ALLOCATE` + full compact fleet sync (`f,d,st,m,dt,rd,s,o,w`), sequence-ID (`seq`) stale-reply protection, direct outbound (`--esp32-host`) and Reverse LAN Listener (`0.0.0.0:8765`) modes, live `get_telemetry()`, and rate-limited local fallback. Works identically across physical ESP32 (`esp32_physical/`), Wokwi (`esp32/`), and Python Mock (`src/esp32_mock/`).
- **`ESP32BLEAllocator`**: Persistent-session BLE GATT proxy (`BleakClient`) with MTU 512 negotiation, `<120B` chunked `I:`/`E:`/`S:`/`A:` frames, live state sync, and local fallback.
- **`AllocatorFactory.create(name: str, config: Optional[SimulationConfig] = None) -> Allocator`**.

### 5.6 `src/generator/request_generator.py`
- **`RequestGenerator(config: SimulationConfig)`**:
  - `generate() -> list[CallRequest]`
  - `save_csv(calls: list[CallRequest], path: str | Path) -> Path`
  - `load_csv(path: str | Path, sensor_cfg: SensorConfig | None = None, seed: int = 42, config: SimulationConfig | None = None) -> list[CallRequest]` (Fail-Fast validation on load).

### 5.7 `src/simulator/`
- **`Simulator(config: SimulationConfig, allocator: Allocator, dt: float = 0.1, sensor_seed: Optional[int] = None)`**:
  - `load_requests(calls: list[CallRequest]) -> None` (Fail-Fast validation of bounds, eligibility, and weight limits).
  - `inject_call(src: int, target: int, weight_kg: Optional[float] = None) -> CallRequest`
  - `step() -> bool`
  - `run(max_extra_time: float = 900.0) -> SimulationResult`
  - `get_state_snapshot() -> dict` (includes live `allocator_telemetry` when running ESP32 HIL)
- **`OutputWriter`**:
  - `write_allocated_requests(calls, path)` $\rightarrow$ `time,src,target,elevator_id`
  - `write_elevator_stops(stops, path)` $\rightarrow$ `time,floor,elevator_id`
  - `write_combined_output(calls, stops, path, alias_path=None)` $\rightarrow$ interleaved `REQUEST,time,src,target,elevator_id` and `STOP,time,floor,elevator_id`
  - `format_combined_csv_text(calls, stops) -> str`
  - `write_trace(trace_rows, path)` $\rightarrow$ detailed sensor telemetry CSV
