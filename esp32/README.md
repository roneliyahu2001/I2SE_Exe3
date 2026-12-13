# Digital ESP32 (Wokwi) & PlatformIO Firmware (`esp32/`)

This folder contains the **PlatformIO / C++17 ESP32 firmware** used for:
1. **Digital ESP32 Simulation in Wokwi** (`wokwi.toml` + `diagram.json` — runs the real compiled ESP32 C++ binary on a simulated ESP32-DevKitC-v4 with `localhost:8765` TCP forwarding, no physical board needed).
2. **PlatformIO Hardware Builds** supporting **WiFi TCP JSON**, **Bluetooth Low Energy (NimBLE GATT)**, or **Dual WiFi + BLE** modes.

> **Looking for the other ESP32 options in this repository?**
> - **Physical ESP32 Board (Arduino IDE, zero external libraries):** see [`../esp32_physical/README.md`](../esp32_physical/README.md) — ready-to-flash sketch currently deployed on the physical chip over a 2.4 GHz Hotspot.
> - **Instant Digital Python Mock Server (zero build required):** see [`../src/esp32_mock/README.md`](../src/esp32_mock/README.md) — run `python main.py mock-esp32` to test the exact same TCP/JSON wire protocol locally.

---

## 1. Files in This Folder

| File | Purpose |
| :--- | :--- |
| `platformio.ini` | PlatformIO build environments: `esp32_wifi`, `esp32_ble`, and `esp32_dual` (`ArduinoJson` + `NimBLE-Arduino`). |
| `wokwi.toml` | Wokwi simulator configuration loading `.pio/build/esp32_wifi/firmware.bin` and forwarding `localhost:8765 -> target:8765`. |
| `diagram.json` | Wokwi circuit definition (`board-esp32-devkit-c-v4` wired to `$serialMonitor`). |
| `src/main.cpp` | Firmware entrypoint: WiFi TCP server (defaults to `Wokwi-GUEST` with SoftAP fallback), NimBLE GATT server, static pre-allocated JSON/RX/TX buffers, and `seq`-aware fused `ALLOCATE` handler. |
| `src/allocator.h` / `src/allocator.cpp` | Deterministic C++17 `SmartElevatorAllocator` (`SmartDD-MCT`) with input validation guards. |
| `src/protocol.h` | Shared TCP port (`8765`), BLE GATT Service/Characteristic UUIDs, and command constants. |

---

## 2. Option A — Run Digitally in Wokwi Simulator

1. **Build the WiFi firmware with PlatformIO:**
   ```bash
   cd esp32
   pio run -e esp32_wifi
   ```
2. **Start the Wokwi simulation** (using the **Wokwi for VS Code** extension or `wokwi-cli` inside `esp32/`):
   - Wokwi loads `esp32/wokwi.toml` and `esp32/diagram.json`, boots the ESP32 on `Wokwi-GUEST`, and forwards `localhost:8765 -> ESP32:8765`.
   - Wait until the Wokwi Serial Monitor prints `[WiFi] Connected! IP: ...:8765`.
3. **Connect the PC Simulator or Web GUI to the simulated ESP32:**
   ```bash
   # From repository root:
   python main.py simulate -c config/default_building.json -a esp32_wifi --esp32-host 127.0.0.1
   # Or interactive Web GUI:
   python main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 127.0.0.1 --port 8080
   ```

---

## 3. Option B — Build & Flash via PlatformIO (WiFi / BLE / Dual)

```bash
cd esp32

# Build & flash WiFi TCP JSON mode:
pio run -e esp32_wifi -t upload

# OR build & flash BLE GATT mode:
pio run -e esp32_ble -t upload

# OR dual WiFi + BLE mode:
pio run -e esp32_dual -t upload

# Open Serial Monitor (115200 baud) to inspect IP address / BLE status:
pio device monitor -b 115200
```

- **Status LED (`GPIO 2`):** Flashes briefly on every on-chip `ALLOCATE` computation (~100–280 $\mu\text{s}$).
- **SoftAP Fallback:** If `Wokwi-GUEST` (or custom `WIFI_STA_SSID_DEFAULT`) is unavailable on a physical board, the firmware automatically creates SoftAP `SmartElevator-ESP32` / `elevator1234` on `192.168.4.1:8765`.

---

## 4. Wire Protocol Reference

### WiFi Mode (Newline-Delimited JSON over TCP Port `8765`)

1. **Initialize Building (`INIT`)** — sent once at simulation startup (and automatically re-sent on reconnect):
   ```json
   {"cmd":"INIT","seq":1,"min_floor":-1,"max_floor":18,"lobby_floor":0,"elevators":[{"id":0,"speed":2.5,"open_time":2.0,"close_time":2.0,"start_time":1.2,"stop_time":1.2,"dwell":0.2,"capacity_passengers":8,"max_weight_kg":640.0,"min_floor":-1,"max_floor":18,"initial_floor":0}]}
   ```
   Reply: `{"seq":1,"status":"OK","elevators":4}`

2. **Fused Single-Round-Trip State Sync + Allocation (`ALLOCATE`)** — default fast path:
   `ALLOCATE` carries an `"elevators"` array with compact keys (`f,d,st,m,dt,rd,s,o,w`) and `[src,target,time,weight]` tuples, echoing `seq` to safely discard stale replies across transient timeouts:
   ```json
   {"cmd":"ALLOCATE","seq":2,"time":12.5,"src":0,"target":8,"weight_kg":75.0,"elevators":[{"id":0,"f":3.2,"d":1,"st":1,"m":1,"dt":0.0,"rd":0.0,"s":[5,9],"o":[[0,5,2.1,76.0]],"w":[]}]}
   ```
   Reply:
   ```json
   {"seq":2,"status":"OK","elevator_id":2,"estimated_wait":6.4,"compute_us":145,"route":[0,8]}
   ```

3. **Standalone `STATE` & `PING`** — supported for backward compatibility and health checks:
   - `{"cmd":"PING","seq":3}` $\rightarrow$ `{"seq":3,"status":"OK","device":"ESP32-SmartElevator","elevators":4}`
   - `{"cmd":"STATE","time":12.5,"elevators":[...]}` $\rightarrow$ `{"status":"OK"}`

### BLE GATT Mode (`SmartElevator-ESP32` — Persistent Session & MTU-Safe Protocol)

- **Service UUID:** `4fafc201-1fb5-459e-8fcc-c5c9c331914b`
- **Write Characteristic:** `beb5483e-36e1-4688-b7f5-ea07361b26a8`
- **Notify / Read Characteristic:** `cba1d466-344c-4be3-ab3f-189f80dd7518`
- **MTU Negotiation:** Firmware calls `NimBLEDevice::setMTU(512)`; PC client (`ESP32BLEAllocator`) maintains a single persistent `BleakClient` session and keeps every frame under **120 bytes**:
  - `I:<min_floor>,<max_floor>,<lobby_floor>` $\rightarrow$ `OK,I`
  - `E:<id>,<spd*10>,<open*10>,<close*10>,<start*10>,<stop*10>,<cap>,<max_w>,<min_f>,<max_f>,<init_f>` $\rightarrow$ `OK,E`
  - `S:<id>,<floor*10>,<state_code>,<dir>,<onboard_cnt>,<stops_slash_or_dash>;...` $\rightarrow$ `OK,S`
  - `A:<req_id>,<src>,<target>,<time>` $\rightarrow$ `<elevator_id>,<estimated_wait>,<compute_us>`
