# Digital ESP32 Mock Server (`src/esp32_mock/`)

A lightweight, pure-Python **Digital ESP32 TCP/JSON Server** that speaks the **exact same wire protocol** as the physical ESP32 (`esp32_physical/`) and Wokwi ESP32 (`esp32/`) firmware—allowing instant Hardware-in-the-Loop (HIL) testing, CI verification, and live GUI demos without physical hardware or Wokwi.

---

## What It Does

- **`mock_esp32_server.py`**:
  - Hosts `MockESP32TCPServer` (threaded TCP server on port `8765`, bound to `0.0.0.0` by default).
  - Maintains a shadow `Building` and runs `SmartDestinationDispatchAllocator` (`SmartDD-MCT`) on every `ALLOCATE` request.
  - Supports the full protocol:
    - `PING` — liveness check (`status`, `device`, `elevators`).
    - `INIT` — configures building floor bounds and static elevator kinematics.
    - `STATE` — standalone state sync (verbose or compact keys).
    - **Fused `ALLOCATE`** — single-round-trip compact fleet sync (`f,d,st,m,dt,rd,s,o,w` + `[src,target,time,weight]` tuples) + allocation with `seq` echo, `compute_us`, and `route`.
  - Enforces strict input guards rejecting `src == target`, `time < 0`, `weight_kg <= 0`, or unservable floor pairs with structured `{"status":"ERROR","elevator_id":-1}` replies.

---

## How to Run (Digital ESP32 Mode)

**Terminal 1 — Start the Digital Mock ESP32 Server:**
```bash
python main.py mock-esp32 --host 127.0.0.1 --port 8765
```

**Terminal 2 — Run the Simulator or Live Web GUI against it:**
```bash
# CLI batch simulation:
python main.py simulate -c config/default_building.json -a esp32_wifi --esp32-host 127.0.0.1

# Interactive Web GUI (watch the live green `ESP32: X OK | RTT ...ms` badge in the header):
python main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 127.0.0.1 --port 8080
```
