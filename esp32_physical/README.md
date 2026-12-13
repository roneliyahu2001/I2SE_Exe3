# Physical ESP32 Smart Elevator COP Sketch (`esp32_physical/`)

Ready-to-flash **Arduino IDE** sketch running the **Online Destination-Dispatch (`SmartDD-MCT`) COP Allocator** on a physical ESP32 over your **2.4 GHz iPhone Personal Hotspot** (`RAN'S IPHONE`), with full structured `Serial` (`115200` baud) debug logging for every incoming request and COP decision.

## Files in This Folder
- `esp32_physical.ino` — Main Arduino sketch (2.4 GHz Hotspot Wi-Fi + auto-reconnect, dual inbound/outbound TCP bridge, `LED_BUILTIN` status, structured Serial logger, startup COP self-test, and `TEST_MODE`).
- `mini_json.h` — Built-in zero-dependency JSON parser (no external `ArduinoJson` library install required!).
- `allocator.h` / `allocator.cpp` — Deterministic C++ `SmartElevatorAllocator` (`SmartDD-MCT`) with cooperative `yield()` watchdog protection.
- `protocol.h` — Shared TCP port (`8765`), JSON command tags, and fixed SRAM buffer sizes.

## Quick Flash & Run Steps
1. **iPhone Hotspot:** Open **Settings -> Personal Hotspot** on `RAN'S IPHONE`, enable **Allow Others to Join**, and turn **ON `Maximize Compatibility`** (2.4 GHz).
2. **Connect Windows PC** to `RAN'S IPHONE`, open `cmd`, run `ipconfig`, and note your PC's Wi-Fi IPv4 address (`172.20.10.X`).
3. **Open `esp32_physical/esp32_physical.ino`** in Arduino IDE, set `SERVER_IP = "172.20.10.<YOUR_PC_IP>"` (line 41), select **ESP32 Dev Module**, and click **Upload** (no extra libraries needed!).
4. **Open Arduino Serial Monitor** at **`115200` baud** — verify the startup `[SELF-TEST]` COP output, solid `LED_BUILTIN` (GPIO 2), and printed `ESP32 Local IP`.
5. **Start the PC Simulator GUI:**
   ```cmd
   python main.py gui -c config/morning_up_peak.json -a esp32_wifi --port 8080
   ```
   *(Or explicitly target the ESP32's IP directly: `python main.py gui -c config/morning_up_peak.json -a esp32_wifi --esp32-host 172.20.10.<ESP32_IP>`)*
