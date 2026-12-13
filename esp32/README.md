# ESP32 Embedded Smart Elevator Controller (`esp32/`)

This directory contains the standalone C++ firmware running the **Smart Destination-Dispatch Marginal Cost Allocator (DD-MCT)** directly on an **ESP32 microcontroller** (Xtensa LX6 dual-core @ 240 MHz), supporting both **WiFi (TCP/JSON)** and **Bluetooth Low Energy (NimBLE GATT)** communication with the PC Simulator.

---

## 1. Hardware & Wiring

- **Board**: Any standard ESP32 DevKit v1 (`esp32dev`, ESP-WROOM-32).
- **USB**: Connect via USB-C / Micro-USB data cable for power, flashing, and `115200` baud serial monitor diagnostics.
- **On-Board Status LED (`GPIO 2`)**: Flashes briefly during every on-chip `ALLOCATE` execution (typically 100–280 $\mu\text{s}$).
- *(Optional)* External SSD1306 I2C OLED display can be wired to `SDA = GPIO 21`, `SCL = GPIO 22` to display the latest assigned elevator ID.

---

## 2. Flashing Instructions

### Option A: PlatformIO (Recommended)

```bash
cd esp32

# Build & flash WiFi TCP JSON mode:
pio run -e esp32_wifi -t upload

# OR build & flash BLE GATT mode:
pio run -e esp32_ble -t upload

# OR dual WiFi + BLE mode:
pio run -e esp32_dual -t upload

# Monitor serial output to read ESP32 IP address / BLE status:
pio device monitor -b 115200
```

### Option B: Arduino IDE

1. Install **ESP32 Board Support** (`esp32 by Espressif Systems`) via Boards Manager.
2. Install **ArduinoJson (v7.x)** (and **NimBLE-Arduino** if enabling BLE) via Library Manager.
3. Copy `src/main.cpp`, `src/allocator.h`, `src/allocator.cpp`, and `src/protocol.h` into a sketch folder named `esp32_smart_elevator` (renaming `main.cpp` to `esp32_smart_elevator.ino`).
4. Set `#define COMM_MODE_WIFI 1` or `#define COMM_MODE_BLE 1`, select **ESP32 Dev Module**, and click **Upload**.

---

## 3. Wire Protocol Reference

### WiFi Mode (Newline-Delimited JSON over TCP Port `8765`)

1. **Initialize Building (`INIT`)** — sent once at simulation startup:
   ```json
   {"cmd":"INIT","min_floor":-1,"max_floor":18,"lobby_floor":0,"elevators":[{"id":0,"speed":2.5,"open_time":2.0,"close_time":2.0,"start_time":1.2,"stop_time":1.2,"capacity_passengers":8,"max_weight_kg":640.0,"min_floor":-1,"max_floor":18,"initial_floor":0}]}
   ```
   Reply: `{"status":"OK","elevators":4}`

2. **Fused Single-Round-Trip Delta Sync + Allocation (`ALLOCATE`)** — default fast path:
   `ALLOCATE` carries an optional `"elevators"` array containing only elevators whose state changed since the last acknowledged call (using compact keys `f,d,m,rd,s,o,w` and `[src,target,time,weight]` tuples, while remaining 100% backward-compatible with standalone `STATE` and verbose keys):
   ```json
   {"cmd":"ALLOCATE","seq":2,"time":12.5,"src":0,"target":8,"weight_kg":75.0,"elevators":[{"id":0,"f":3.2,"d":1,"m":1,"rd":0.0,"s":[5,9],"o":[[0,5,2.1,76.0]],"w":[]}]}
   ```
   Reply (echoing `seq` for stale-reply protection across transient timeouts):
   ```json
   {"seq":2,"status":"OK","elevator_id":2,"estimated_wait":6.4,"compute_us":145,"route":[0,8]}
   ```

3. **Standalone State Sync (`STATE`)** — optional/backward-compatible:
   ```json
   {"cmd":"STATE","time":12.5,"elevators":[{"id":0,"current_floor":3.2,"direction":1,"is_moving":true,"remaining_door_time":0.0,"route_stops":[5,9],"onboard":[...],"waiting":[...]}]}
   ```
   Reply: `{"status":"OK"}`

### BLE GATT Mode (`SmartElevator-ESP32` — Persistent Session & MTU-Safe Protocol)

- **Service UUID**: `4fafc201-1fb5-459e-8fcc-c5c9c331914b`
- **Write Characteristic**: `beb5483e-36e1-4688-b7f5-ea07361b26a8`
- **Notify / Read Characteristic**: `cba1d466-344c-4be3-ab3f-189f80dd7518`
- **MTU Negotiation**: Firmware calls `NimBLEDevice::setMTU(512)` on boot; the PC client (`ESP32BLEAllocator`) keeps a single **persistent `BleakClient` session** across the simulation and strictly limits every write frame to **< 120 bytes**:
  1. **Chunked Initialization** (sent once at startup):
     - `I:<min_floor>,<max_floor>,<lobby_floor>` $\rightarrow$ replies `OK,I`
     - `E:<id>,<spd*10>,<open*10>,<close*10>,<start*10>,<stop*10>,<cap>,<max_w>,<min_f>,<max_f>,<init_f>` (one frame per elevator) $\rightarrow$ replies `OK,E`
  2. **Compact Live State Sync** (sent before every allocation, auto-chunked if > 115 bytes):
     - `S:<id>,<floor*10>,<state_code>,<dir>,<onboard_cnt>,<stops_slash_or_dash>;...` $\rightarrow$ replies `OK,S`
  3. **Allocation Request**:
     - `A:<req_id>,<src>,<target>,<time>` $\rightarrow$ replies `<elevator_id>,<estimated_wait>,<compute_us>` (or `ERR,<reason>` if `src == target` or `time < 0`)

---

## 4. Running with the PC Simulator

### With Physical ESP32 (WiFi Mode)
1. Connect your PC to the ESP32 SoftAP (`SmartElevator-ESP32` / `elevator1234`, IP `192.168.4.1`) or configure your local WiFi SSID in `esp32/src/main.cpp`.
2. Update `esp32.wifi_host` in your JSON config (e.g., `192.168.4.1`) and run:
   ```bash
   python main.py simulate -c config/default_building.json -a esp32_wifi
   ```

### With Physical ESP32 (BLE Mode)
```bash
python main.py simulate -c config/default_building.json -a esp32_ble
```

### Without Physical Hardware (Mock ESP32 HIL Server)
In Terminal 1:
```bash
python main.py mock-esp32 --host 127.0.0.1 --port 8765
```
In Terminal 2:
```bash
python main.py simulate -c config/default_building.json -a esp32_wifi
```
