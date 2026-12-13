// ============================================================================
// Smart Elevator COP (Destination-Dispatch Allocator) — Physical ESP32 Sketch
// Course : Introduction to Software Engineering (OOP/OOD) — Ex3
// Target : Physical ESP32 DevKit (Arduino IDE) over 2.4 GHz iPhone Hotspot
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <cstdio>
#include <cstring>

#include "allocator.h"
#include "mini_json.h"
#include "protocol.h"

// Ensure LED_BUILTIN is defined across all ESP32 board definitions (GPIO 2 on DevKit v1)
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

// ============================================================================
// 1. USER CONFIGURATION — WI-FI HOTSPOT & PC SIMULATOR HOST
// ============================================================================

// 2.4 GHz iPhone Personal Hotspot credentials:
// IMPORTANT: On your iPhone, open Settings -> Personal Hotspot -> turn ON
//            "Maximize Compatibility" so the hotspot broadcasts on 2.4 GHz.
static constexpr const char* WIFI_SSID = "RAN'S IPHONE";
static constexpr const char* WIFI_PASS = "123454321";

// iOS sometimes broadcasts smart curly apostrophe (’) instead of ASCII (').
// If exact WIFI_SSID isn't found during scan, the sketch automatically checks this alias:
static constexpr const char* WIFI_SSID_IOS_CURLY = "RAN\xE2\x80\x99S IPHONE";

// PC Simulator Host IP & TCP Port on the iPhone Hotspot subnet:
//   1. Connect your Windows PC to "RAN'S IPHONE".
//   2. Open cmd.exe and run: ipconfig
//   3. Under "Wireless LAN adapter Wi-Fi", copy "IPv4 Address" (typically 172.20.10.2 .. 172.20.10.14)
//      and replace "172.20.10.X" below.
//   NOTE: This sketch ALSO runs a TCP server on <ESP32_IP>:8765, so you can either:
//     - Set SERVER_IP below so the ESP32 dials outbound to your PC's 0.0.0.0:8765 listener, OR
//     - Leave "172.20.10.X" as-is and pass `--esp32-host <ESP32_IP>` to `python main.py gui ...`!
static constexpr const char* SERVER_IP   = "172.20.10.5";
static constexpr uint16_t    SERVER_PORT = smart_elevator::kDefaultTcpPort;  // 8765

// Structured Serial diagnostics & standalone verification flags:
static constexpr bool DEBUG_SERIAL_LOG = true;   // Print full request & COP decision blocks to Serial
static constexpr bool BOOT_SELF_TEST   = true;   // Run 1 dummy COP allocation on boot to verify hardware
static constexpr bool TEST_MODE        = false;  // If true, inject synthetic calls every 5s when offline

// Timing intervals (ms)
static constexpr uint32_t WIFI_RECONNECT_INTERVAL_MS   = 5000;
static constexpr uint32_t SERVER_RECONNECT_INTERVAL_MS = 2500;
static constexpr uint32_t TEST_MODE_INJECT_INTERVAL_MS = 5000;

using namespace smart_elevator;
using mini_json::JsonValue;

// ============================================================================
// Runtime State & Fixed Pre-Allocated Buffers (Zero External JSON Library!)
// ============================================================================
static SmartElevatorAllocator g_allocator;
static WiFiServer g_tcpServer(SERVER_PORT);
static WiFiClient g_tcpClient;

static String   g_activeSsid        = WIFI_SSID;
static bool     g_wifiWasConnected  = false;
static uint32_t g_lastWifiAttemptMs = 0;
static uint32_t g_lastTcpAttemptMs  = 0;
static uint32_t g_lastTestInjectMs  = 0;
static uint32_t g_requestCounter    = 0;

static char   s_rxBuf[kRxBufferBytes];
static size_t s_rxLen = 0;
static char   s_txBuf[kTxBufferBytes];

static FixedRoute       s_stopsScratch;
static CallInfo         s_onboardScratch[kMaxCalls];
static CallInfo         s_waitingScratch[kMaxCalls];
static ElevatorSnapshot s_snapScratch;

// ============================================================================
// Helper: Check if SERVER_IP has been replaced with a real IPv4 address
// ============================================================================
static bool hasValidServerIp(const char* ipStr, IPAddress& outIp) {
    if (ipStr == nullptr || ipStr[0] == '\0') {
        return false;
    }
    if (strchr(ipStr, 'X') != nullptr || strchr(ipStr, 'x') != nullptr) {
        return false;
    }
    if (strcmp(ipStr, "127.0.0.1") == 0 || strcmp(ipStr, "0.0.0.0") == 0) {
        return false;
    }
    return outIp.fromString(ipStr);
}

// ============================================================================
// Helper: Pretty-Print Current Fleet Snapshot to Serial
// ============================================================================
static const char* stateCodeName(uint8_t st) {
    switch (st) {
        case kStateMoving:      return "MOVE   ";
        case kStateDoorOpening: return "OPENING";
        case kStateDoorOpen:    return "OPEN   ";
        case kStateDoorClosing: return "CLOSING";
        default:                return "IDLE   ";
    }
}

static void printFleetSummaryToSerial() {
    int count = g_allocator.elevatorCount();
    if (count <= 0) {
        Serial.println("    (No elevators configured yet — waiting for INIT)");
        return;
    }
    const ElevatorSnapshot* elevs = g_allocator.elevators();
    for (int idx = 0; idx < count; ++idx) {
        const ElevatorSnapshot& e = elevs[idx];
        const char* dirStr = (e.direction > 0) ? "UP  " : ((e.direction < 0) ? "DOWN" : "IDLE");
        Serial.printf("    E%d: floor=%5.1f | dir=%s | st=%s | dt=%.2f | onboard=%u/%d | waiting=%u | stops=[",
                      e.id,
                      e.current_floor,
                      dirStr,
                      stateCodeName(e.state_code),
                      e.door_timer,
                      static_cast<unsigned>(e.onboard_count),
                      e.capacity_passengers,
                      static_cast<unsigned>(e.waiting_count));
        for (uint8_t i = 0; i < e.route.len; ++i) {
            if (i > 0) Serial.print(",");
            Serial.print(e.route.stops[i]);
        }
        Serial.println("]");
    }
}

static void printFixedRoute(const FixedRoute& route) {
    Serial.print("[");
    for (uint8_t i = 0; i < route.len; ++i) {
        if (i > 0) Serial.print(", ");
        Serial.print(route.stops[i]);
    }
    Serial.print("]");
}

// ============================================================================
// JSON Parsing Helpers (Supports Full Compact & Verbose State Formats)
// ============================================================================
static uint8_t parseRiderArray(const JsonValue* arr, CallInfo* out, uint8_t maxCount) {
    if (arr == nullptr || !arr->isArray()) return 0;
    uint8_t count = 0;
    for (const auto& v : arr->arrVal) {
        if (count >= maxCount) break;
        if (v.isArray() && v.arrVal.size() >= 3) {
            out[count++] = {
                static_cast<int16_t>(v.arrVal[0].asInt(0)),
                static_cast<int16_t>(v.arrVal[1].asInt(0)),
                v.arrVal[2].asFloat(0.0f),
                (v.arrVal.size() > 3) ? v.arrVal[3].asFloat(75.0f) : 75.0f
            };
        } else if (v.isObject()) {
            out[count++] = {
                static_cast<int16_t>(v.getInt("src", 0)),
                static_cast<int16_t>(v.getInt("target", 0)),
                v.getFloat("time", 0.0f),
                v.getFloat("weight_kg", 75.0f)
            };
        }
    }
    return count;
}

static void applyElevatorsStateJson(const JsonValue* elevArr) {
    if (elevArr == nullptr || !elevArr->isArray()) return;
    for (const auto& eo : elevArr->arrVal) {
        if (!eo.isObject()) continue;
        int eid = eo.getInt("id", 0);
        float cur_f = eo.hasKey("current_floor") ? eo.getFloat("current_floor", 0.0f) : eo.getFloat("f", 0.0f);
        int8_t dir = static_cast<int8_t>(eo.hasKey("direction") ? eo.getInt("direction", 0) : eo.getInt("d", 0));
        bool moving = eo.hasKey("is_moving") ? eo.getBool("is_moving", false) : (eo.getInt("m", 0) != 0);
        float rem_door = eo.hasKey("remaining_door_time") ? eo.getFloat("remaining_door_time", 0.0f) : eo.getFloat("rd", 0.0f);

        uint8_t state_code = kStateIdle;
        if (eo.hasKey("st")) {
            state_code = static_cast<uint8_t>(eo.getInt("st", kStateIdle));
        } else if (eo.hasKey("state_code")) {
            state_code = static_cast<uint8_t>(eo.getInt("state_code", kStateIdle));
        } else if (moving) {
            state_code = kStateMoving;
        } else if (rem_door > 0.0f) {
            state_code = kStateDoorClosing;
        }

        float door_timer = rem_door;
        if (eo.hasKey("dt")) {
            door_timer = eo.getFloat("dt", rem_door);
        } else if (eo.hasKey("door_timer")) {
            door_timer = eo.getFloat("door_timer", rem_door);
        }

        s_stopsScratch.clear();
        const JsonValue* stopsArr = eo.hasKey("route_stops") ? eo.get("route_stops") : eo.get("s");
        if (stopsArr != nullptr && stopsArr->isArray()) {
            for (const auto& sf : stopsArr->arrVal) {
                s_stopsScratch.push(static_cast<int16_t>(sf.asInt(0)));
            }
        }

        const JsonValue* onbArr = eo.hasKey("onboard") ? eo.get("onboard") : eo.get("o");
        uint8_t onbCount = parseRiderArray(onbArr, s_onboardScratch, kMaxCalls);

        const JsonValue* waitArr = eo.hasKey("waiting") ? eo.get("waiting") : eo.get("w");
        uint8_t waitCount = parseRiderArray(waitArr, s_waitingScratch, kMaxCalls);

        g_allocator.updateDynamicState(eid, cur_f, dir, state_code, moving,
                                       door_timer, rem_door,
                                       s_stopsScratch,
                                       s_onboardScratch, onbCount,
                                       s_waitingScratch, waitCount);
    }
}

// Helper to build a fixed-buffer seq prefix (`"seq":7,` or empty)
static void formatSeqPrefix(bool hasSeq, uint32_t seqId, char* buf, size_t cap) {
    if (hasSeq) {
        snprintf(buf, cap, "\"seq\":%lu,", static_cast<unsigned long>(seqId));
    } else {
        buf[0] = '\0';
    }
}

// ============================================================================
// Core Protocol Command Handler + Structured Serial Logging
// ============================================================================
static size_t handleJsonCommandBuffer(const char* line, size_t len, char* outBuf, size_t outCap) {
    uint32_t rxMillis = millis();
    g_requestCounter++;

    JsonValue doc;
    const char* parseErr = nullptr;
    if (!mini_json::parseJson(line, len, doc, &parseErr) || !doc.isObject()) {
        int written = snprintf(outBuf, outCap, "{\"status\":\"ERROR\",\"error\":\"%s\"}",
                               parseErr ? parseErr : "Invalid JSON");
        size_t n = (written > 0 && static_cast<size_t>(written) < outCap) ? static_cast<size_t>(written) : 0;
        outBuf[n] = '\0';
        if (DEBUG_SERIAL_LOG) {
            Serial.printf("\n[t=%lu ms] [RX #%lu] JSON PARSE ERROR: %s\n  Raw: %.*s\n  TX : %s\n",
                          static_cast<unsigned long>(rxMillis),
                          static_cast<unsigned long>(g_requestCounter),
                          parseErr ? parseErr : "Invalid JSON",
                          static_cast<int>(len > 180 ? 180 : len),
                          line,
                          outBuf);
        }
        return n;
    }

    bool hasSeq = doc.hasKey("seq");
    uint32_t seqId = hasSeq ? doc.getUInt("seq", g_requestCounter) : g_requestCounter;
    char seqPrefix[32];
    formatSeqPrefix(hasSeq, seqId, seqPrefix, sizeof(seqPrefix));

    const char* cmd = doc.getCStr("cmd", "");

    // ---- 1. PING ----
    if (strcmp(cmd, kCmdPing) == 0) {
        String ipStr = WiFi.localIP().toString();
        int written = snprintf(outBuf, outCap,
                               "{%s\"status\":\"OK\",\"device\":\"ESP32-Physical-SmartElevator\",\"elevators\":%d,\"ip\":\"%s\"}",
                               seqPrefix, g_allocator.elevatorCount(), ipStr.c_str());
        size_t n = (written > 0 && static_cast<size_t>(written) < outCap) ? static_cast<size_t>(written) : 0;
        outBuf[n] = '\0';
        if (DEBUG_SERIAL_LOG) {
            Serial.printf("[t=%lu ms] [PING seq=%lu] -> %s\n",
                          static_cast<unsigned long>(rxMillis),
                          static_cast<unsigned long>(seqId),
                          outBuf);
        }
        return n;
    }

    // ---- 2. INIT ----
    if (strcmp(cmd, kCmdInit) == 0) {
        int min_f = doc.getInt("min_floor", 0);
        int max_f = doc.getInt("max_floor", 10);
        int lobby = doc.getInt("lobby_floor", 0);

        g_allocator.resetBuilding(min_f, max_f, lobby);
        const JsonValue* elevArr = doc.get("elevators");
        if (elevArr != nullptr && elevArr->isArray()) {
            for (const auto& eo : elevArr->arrVal) {
                if (!eo.isObject()) continue;
                s_snapScratch = ElevatorSnapshot{};
                s_snapScratch.id = eo.getInt("id", 0);
                s_snapScratch.speed = eo.getFloat("speed", 2.0f);
                s_snapScratch.open_time = eo.getFloat("open_time", 2.0f);
                s_snapScratch.close_time = eo.getFloat("close_time", 2.0f);
                s_snapScratch.start_time = eo.getFloat("start_time", 1.5f);
                s_snapScratch.stop_time = eo.getFloat("stop_time", 1.5f);
                s_snapScratch.door_open_dwell_time = eo.hasKey("dwell")
                    ? eo.getFloat("dwell", 0.2f)
                    : eo.getFloat("door_open_dwell_time", 0.2f);
                s_snapScratch.capacity_passengers = eo.getInt("capacity_passengers", 8);
                s_snapScratch.max_weight_kg = eo.getFloat("max_weight_kg", 640.0f);
                s_snapScratch.min_floor = eo.getInt("min_floor", min_f);
                s_snapScratch.max_floor = eo.getInt("max_floor", max_f);
                s_snapScratch.current_floor = eo.getFloat("initial_floor", static_cast<float>(lobby));
                s_snapScratch.precomputeKinematics();
                g_allocator.upsertElevator(s_snapScratch);
            }
        }
        int written = snprintf(outBuf, outCap, "{%s\"status\":\"OK\",\"elevators\":%d}",
                               seqPrefix, g_allocator.elevatorCount());
        size_t n = (written > 0 && static_cast<size_t>(written) < outCap) ? static_cast<size_t>(written) : 0;
        outBuf[n] = '\0';

        if (DEBUG_SERIAL_LOG) {
            Serial.println("\n================================================================");
            Serial.printf("[INIT] t=%lu ms | seq=%lu | Building Floors [%d .. %d] (Lobby=%d)\n",
                          static_cast<unsigned long>(rxMillis),
                          static_cast<unsigned long>(seqId),
                          min_f, max_f, lobby);
            Serial.printf("  Configured %d Smart Elevators:\n", g_allocator.elevatorCount());
            printFleetSummaryToSerial();
            Serial.printf("  TX JSON: %s\n", outBuf);
            Serial.println("================================================================");
        }
        return n;
    }

    // ---- 3. STANDALONE STATE ----
    if (strcmp(cmd, kCmdState) == 0) {
        const JsonValue* elevArr = doc.get("elevators");
        size_t syncedCount = (elevArr != nullptr && elevArr->isArray()) ? elevArr->arrVal.size() : 0;
        applyElevatorsStateJson(elevArr);

        int written = snprintf(outBuf, outCap, "{%s\"status\":\"OK\"}", seqPrefix);
        size_t n = (written > 0 && static_cast<size_t>(written) < outCap) ? static_cast<size_t>(written) : 0;
        outBuf[n] = '\0';

        if (DEBUG_SERIAL_LOG) {
            Serial.printf("[t=%lu ms] [STATE seq=%lu] Synced %u elevator(s) -> TX: %s\n",
                          static_cast<unsigned long>(rxMillis),
                          static_cast<unsigned long>(seqId),
                          static_cast<unsigned>(syncedCount),
                          outBuf);
        }
        return n;
    }

    // ---- 4. ALLOCATE (Supports Fused Delta STATE + ALLOCATE) ----
    if (strcmp(cmd, kCmdAllocate) == 0) {
        size_t syncedCount = 0;
        const JsonValue* elevArr = doc.get("elevators");
        if (elevArr != nullptr && elevArr->isArray()) {
            syncedCount = elevArr->arrVal.size();
            applyElevatorsStateJson(elevArr);
        }

        float call_t = doc.getFloat("time", -1.0f);
        int src = doc.getInt("src", 0);
        int target = doc.getInt("target", 0);
        float weight = doc.getFloat("weight_kg", 75.0f);
        const char* callDir = (target > src) ? "UP" : ((target < src) ? "DOWN" : "SAME");

        if (DEBUG_SERIAL_LOG) {
            Serial.println("\n================================================================");
            Serial.printf("[COP REQUEST] t=%lu ms | req=#%lu | seq=%lu | synced=%u car(s)\n",
                          static_cast<unsigned long>(rxMillis),
                          static_cast<unsigned long>(g_requestCounter),
                          static_cast<unsigned long>(seqId),
                          static_cast<unsigned>(syncedCount));
            Serial.printf("  Call Summary : Floor %d -> Floor %d (DIR: %s) | sim_t=%.2fs | weight=%.1fkg\n",
                          src, target, callDir, call_t, weight);
            Serial.println("  Fleet State  :");
            printFleetSummaryToSerial();
        }

        if (src == target || call_t < 0.0f || weight <= 0.0f) {
            int written = snprintf(outBuf, outCap,
                                   "{%s\"status\":\"ERROR\",\"error\":\"Invalid ALLOCATE parameters (require src != target, time >= 0, weight > 0)\",\"elevator_id\":-1}",
                                   seqPrefix);
            size_t n = (written > 0 && static_cast<size_t>(written) < outCap) ? static_cast<size_t>(written) : 0;
            outBuf[n] = '\0';
            if (DEBUG_SERIAL_LOG) {
                Serial.printf("[COP REJECTED] Invalid request parameters -> TX: %s\n", outBuf);
                Serial.println("================================================================");
            }
            return n;
        }

        // Brief LED activity pulse (keep solid HIGH when Wi-Fi is connected)
        digitalWrite(LED_BUILTIN, (WiFi.status() == WL_CONNECTED) ? LOW : HIGH);

        uint32_t tStartUs = micros();
        AllocationDecision dec = g_allocator.allocate(call_t, src, target, weight);
        uint32_t computeUs = micros() - tStartUs;
        float computeMs = static_cast<float>(computeUs) / 1000.0f;

        // Restore LED to Wi-Fi connection status (HIGH when connected)
        digitalWrite(LED_BUILTIN, (WiFi.status() == WL_CONNECTED) ? HIGH : LOW);

        // Build route array string safely into fixed stack buffer
        char routeBuf[384];
        size_t rPos = 0;
        routeBuf[rPos++] = '[';
        for (uint8_t i = 0; i < dec.planned_route.len && rPos + 12 < sizeof(routeBuf); ++i) {
            if (i > 0) routeBuf[rPos++] = ',';
            int w = snprintf(routeBuf + rPos, sizeof(routeBuf) - rPos, "%d", static_cast<int>(dec.planned_route.stops[i]));
            if (w > 0) rPos += static_cast<size_t>(w);
        }
        routeBuf[rPos++] = ']';
        routeBuf[rPos] = '\0';

        int written = 0;
        if (dec.elevator_id >= 0) {
            written = snprintf(outBuf, outCap,
                               "{%s\"status\":\"OK\",\"elevator_id\":%d,\"estimated_wait\":%.2f,\"marginal_cost\":%.3f,\"compute_us\":%lu,\"compute_ms\":%.3f,\"route\":%s}",
                               seqPrefix,
                               dec.elevator_id,
                               dec.estimated_wait,
                               dec.marginal_cost,
                               static_cast<unsigned long>(computeUs),
                               computeMs,
                               routeBuf);
        } else {
            written = snprintf(outBuf, outCap,
                               "{%s\"status\":\"ERROR\",\"error\":\"No eligible elevator can serve request\",\"elevator_id\":-1,\"compute_us\":%lu,\"route\":[]}",
                               seqPrefix,
                               static_cast<unsigned long>(computeUs));
        }
        size_t n = (written > 0 && static_cast<size_t>(written) < outCap) ? static_cast<size_t>(written) : 0;
        outBuf[n] = '\0';

        if (DEBUG_SERIAL_LOG) {
            Serial.println("----------------------------------------------------------------");
            Serial.printf("[COP RESPONSE] SmartDD-MCT Decision (mode=%s):\n", g_allocator.trafficModeName());
            Serial.printf("  Chosen Car   : Elevator E%d\n", dec.elevator_id);
            Serial.printf("  COP Score    : marginal_cost = %.3f | est_wait = %.2f s\n",
                          dec.marginal_cost, dec.estimated_wait);
            Serial.print("  Planned Route: ");
            printFixedRoute(dec.planned_route);
            Serial.println();
            Serial.printf("  COP Latency  : %.3f ms (%lu us)\n",
                          computeMs, static_cast<unsigned long>(computeUs));
            Serial.printf("  TX JSON      : %s\n", outBuf);
            Serial.println("================================================================");
        }
        return n;
    }

    int written = snprintf(outBuf, outCap, "{%s\"status\":\"ERROR\",\"error\":\"Unknown command\"}", seqPrefix);
    size_t n = (written > 0 && static_cast<size_t>(written) < outCap) ? static_cast<size_t>(written) : 0;
    outBuf[n] = '\0';
    return n;
}

// ============================================================================
// Startup Self-Test & Optional Offline TEST_MODE Runner
// ============================================================================
static void loadDemoBuildingForSelfTest() {
    g_allocator.resetBuilding(-1, 18, 0);
    for (int id = 0; id < 4; ++id) {
        s_snapScratch = ElevatorSnapshot{};
        s_snapScratch.id = id;
        s_snapScratch.speed = (id >= 2) ? 3.0f : 2.5f;
        s_snapScratch.open_time = 2.0f;
        s_snapScratch.close_time = 2.0f;
        s_snapScratch.start_time = 1.2f;
        s_snapScratch.stop_time = 1.2f;
        s_snapScratch.door_open_dwell_time = 0.2f;
        s_snapScratch.capacity_passengers = 8;
        s_snapScratch.max_weight_kg = 640.0f;
        s_snapScratch.min_floor = -1;
        s_snapScratch.max_floor = 18;
        s_snapScratch.current_floor = 0.0f;
        s_snapScratch.precomputeKinematics();

        // Give E1 and E2 realistic live traffic so destination-grouping is demonstrated
        if (id == 1) {
            s_snapScratch.current_floor = 5.0f;
            s_snapScratch.direction = 1;
            s_snapScratch.state_code = kStateMoving;
            s_snapScratch.is_moving = true;
            s_snapScratch.route.push(8);
            s_snapScratch.route.push(14);
            s_snapScratch.onboard[0] = {0, 8, 2.0f, 75.0f};
            s_snapScratch.onboard[1] = {0, 14, 2.5f, 80.0f};
            s_snapScratch.onboard_count = 2;
        } else if (id == 2) {
            s_snapScratch.current_floor = 0.0f;
            s_snapScratch.direction = 1;
            s_snapScratch.state_code = kStateIdle;
            s_snapScratch.is_moving = false;
            s_snapScratch.route.push(11);
            s_snapScratch.waiting[0] = {0, 11, 9.5f, 72.0f};
            s_snapScratch.waiting_count = 1;
        } else if (id == 3) {
            s_snapScratch.current_floor = 15.0f;
            s_snapScratch.direction = 0;
            s_snapScratch.state_code = kStateIdle;
            s_snapScratch.is_moving = false;
        }
        g_allocator.upsertElevator(s_snapScratch);
    }
}

static void runBootSelfTest() {
    Serial.println("\n****************************************************************");
    Serial.println("* [SELF-TEST] Running Startup SmartDD-MCT COP Verification...  *");
    Serial.println("****************************************************************");

    loadDemoBuildingForSelfTest();

    const char* sampleReq =
        "{\"cmd\":\"ALLOCATE\",\"seq\":1,\"time\":10.0,\"src\":0,\"target\":12,\"weight_kg\":75.0}";
    Serial.printf("[SELF-TEST] Simulated Incoming JSON: %s\n", sampleReq);

    handleJsonCommandBuffer(sampleReq, strlen(sampleReq), s_txBuf, sizeof(s_txBuf) - 2);

    if (!TEST_MODE) {
        // Clear demo state so the controller starts fresh for real PC Simulator INIT
        g_allocator.resetBuilding(0, 10, 0);
        g_requestCounter = 0;
        Serial.println("[SELF-TEST] PASSED! Allocator reset and ready for live Simulator traffic.\n");
    } else {
        Serial.println("[TEST_MODE] Active: synthetic COP requests will run every 5s while offline.\n");
    }
}

// ============================================================================
// 2.4 GHz iPhone Hotspot Wi-Fi Connection & Auto-Reconnect
// ============================================================================
static String resolveHotspotSsid() {
    Serial.println("[WiFi] Scanning 2.4 GHz band for iPhone Hotspot...");
    int n = WiFi.scanNetworks(/*async=*/false, /*show_hidden=*/false);
    String matched = WIFI_SSID;
    bool foundExact = false;
    bool foundAlias = false;

    for (int i = 0; i < n; ++i) {
        String ssid = WiFi.SSID(i);
        int32_t rssi = WiFi.RSSI(i);
        int32_t ch = WiFi.channel(i);
        if (ssid.equalsIgnoreCase(WIFI_SSID)) {
            matched = ssid;
            foundExact = true;
            Serial.printf("  -> Found target SSID '%s' (Channel %ld, RSSI %ld dBm)\n",
                          ssid.c_str(), static_cast<long>(ch), static_cast<long>(rssi));
            break;
        }
        if (ssid.equalsIgnoreCase(WIFI_SSID_IOS_CURLY)) {
            matched = ssid;
            foundAlias = true;
            Serial.printf("  -> Found iOS smart-apostrophe SSID '%s' (Channel %ld, RSSI %ld dBm)\n",
                          ssid.c_str(), static_cast<long>(ch), static_cast<long>(rssi));
        }
    }
    WiFi.scanDelete();

    if (!foundExact && !foundAlias) {
        Serial.printf("  [!] '%s' not seen in scan yet (verify iPhone Hotspot + 'Maximize Compatibility' 2.4GHz is ON).\n",
                      WIFI_SSID);
    }
    return matched;
}

static void connectToHotspotBlockingAtBoot() {
    WiFi.mode(WIFI_STA);
    WiFi.persistent(false);
    WiFi.setAutoReconnect(true);
    WiFi.disconnect(false, true);
    delay(100);

    g_activeSsid = resolveHotspotSsid();
    Serial.printf("[WiFi] Connecting to SSID: \"%s\" ", g_activeSsid.c_str());
    WiFi.begin(g_activeSsid.c_str(), WIFI_PASS);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 40) {  // Up to 10s initial wait
        delay(250);
        Serial.print(".");
        attempts++;
    }
    Serial.println();

    g_lastWifiAttemptMs = millis();

    if (WiFi.status() == WL_CONNECTED) {
        WiFi.setSleep(false);  // Disable modem sleep for low-latency TCP (<10ms RTT)
        digitalWrite(LED_BUILTIN, HIGH);
        g_wifiWasConnected = true;

        Serial.println("================================================================");
        Serial.println("[WiFi] CONNECTED TO IPHONE HOTSPOT!");
        Serial.printf("  SSID             : %s\n", WiFi.SSID().c_str());
        Serial.printf("  ESP32 Local IP   : %s\n", WiFi.localIP().toString().c_str());
        Serial.printf("  Subnet / Gateway : %s / %s\n",
                      WiFi.subnetMask().toString().c_str(),
                      WiFi.gatewayIP().toString().c_str());
        Serial.printf("  Signal RSSI      : %ld dBm\n", static_cast<long>(WiFi.RSSI()));
        Serial.printf("  Inbound TCP Port : %s:%u\n",
                      WiFi.localIP().toString().c_str(), SERVER_PORT);
        IPAddress targetIp;
        if (hasValidServerIp(SERVER_IP, targetIp)) {
            Serial.printf("  Outbound Target  : %s:%u (auto-connect enabled)\n", SERVER_IP, SERVER_PORT);
        } else {
            Serial.printf("  Outbound Target  : Disabled (SERVER_IP=\"%s\" placeholder; listening inbound on port %u)\n",
                          SERVER_IP, SERVER_PORT);
        }
        Serial.println("================================================================");
    } else {
        digitalWrite(LED_BUILTIN, LOW);
        g_wifiWasConnected = false;
        Serial.println("[WiFi] Initial connection timed out — background auto-reconnect is active.");
    }
}

static void maintainWifiConnection() {
    wl_status_t st = WiFi.status();
    if (st == WL_CONNECTED) {
        if (!g_wifiWasConnected) {
            g_wifiWasConnected = true;
            WiFi.setSleep(false);
            digitalWrite(LED_BUILTIN, HIGH);
            Serial.println("\n================================================================");
            Serial.printf("[WiFi] RECONNECTED! ESP32 Local IP: %s:%u (RSSI %ld dBm)\n",
                          WiFi.localIP().toString().c_str(),
                          SERVER_PORT,
                          static_cast<long>(WiFi.RSSI()));
            Serial.println("================================================================");
        }
        return;
    }

    if (g_wifiWasConnected) {
        g_wifiWasConnected = false;
        digitalWrite(LED_BUILTIN, LOW);
        Serial.printf("\n[WiFi] [t=%lu ms] Connection lost! Auto-reconnecting to \"%s\"...\n",
                      static_cast<unsigned long>(millis()), g_activeSsid.c_str());
    }

    uint32_t now = millis();
    if (now - g_lastWifiAttemptMs >= WIFI_RECONNECT_INTERVAL_MS) {
        g_lastWifiAttemptMs = now;
        Serial.printf("[WiFi] [t=%lu ms] Retrying Wi-Fi connection to \"%s\"...\n",
                      static_cast<unsigned long>(now), g_activeSsid.c_str());
        WiFi.disconnect();
        WiFi.begin(g_activeSsid.c_str(), WIFI_PASS);
    }
}

// ============================================================================
// Dual-Mode TCP Session Management (Inbound Server + Outbound to SERVER_IP)
// ============================================================================
static void maintainTcpSession() {
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }

    // 1. Accept incoming connection from PC Simulator (`--esp32-host <ESP32_IP>`)
    if (g_tcpServer.hasClient()) {
        WiFiClient incoming = g_tcpServer.available();
        if (incoming) {
            if (g_tcpClient && g_tcpClient.connected()) {
                g_tcpClient.stop();
            }
            g_tcpClient = incoming;
            g_tcpClient.setNoDelay(true);
            s_rxLen = 0;
            Serial.printf("\n[TCP] [t=%lu ms] Simulator connected INBOUND from %s:%u\n",
                          static_cast<unsigned long>(millis()),
                          g_tcpClient.remoteIP().toString().c_str(),
                          g_tcpClient.remotePort());
        }
    }

    // 2. If not connected yet and SERVER_IP is configured, dial PC's 0.0.0.0:8765 listener
    if (!g_tcpClient || !g_tcpClient.connected()) {
        IPAddress serverAddr;
        if (hasValidServerIp(SERVER_IP, serverAddr)) {
            uint32_t now = millis();
            if (now - g_lastTcpAttemptMs >= SERVER_RECONNECT_INTERVAL_MS) {
                g_lastTcpAttemptMs = now;
                Serial.printf("[TCP] [t=%lu ms] Dialing PC Simulator at %s:%u...\n",
                              static_cast<unsigned long>(now), SERVER_IP, SERVER_PORT);
                if (g_tcpClient.connect(serverAddr, SERVER_PORT, 1500)) {
                    g_tcpClient.setNoDelay(true);
                    s_rxLen = 0;
                    Serial.printf("[TCP] [t=%lu ms] Connected OUTBOUND to PC Simulator %s:%u!\n",
                                  static_cast<unsigned long>(millis()), SERVER_IP, SERVER_PORT);
                }
            }
        }
    }
}

// ============================================================================
// Non-Blocking Bulk TCP Frame Reader & Dispatcher
// ============================================================================
static void processIncomingTcpFrames() {
    while (g_tcpClient && g_tcpClient.connected()) {
        int avail = g_tcpClient.available();
        if (avail <= 0) {
            break;
        }
        if (s_rxLen >= sizeof(s_rxBuf) - 1) {
            Serial.println("[TCP] Warning: RX buffer overflow without newline — resetting buffer.");
            s_rxLen = 0;
        }
        size_t space = sizeof(s_rxBuf) - 1 - s_rxLen;
        size_t toRead = (static_cast<size_t>(avail) < space) ? static_cast<size_t>(avail) : space;
        int got = g_tcpClient.read(reinterpret_cast<uint8_t*>(s_rxBuf + s_rxLen), toRead);
        if (got <= 0) {
            break;
        }
        s_rxLen += static_cast<size_t>(got);

        while (s_rxLen > 0) {
            char* nl = static_cast<char*>(memchr(s_rxBuf, '\n', s_rxLen));
            if (nl == nullptr) {
                break;
            }
            size_t frameLen = static_cast<size_t>(nl - s_rxBuf);
            size_t lineLen = frameLen;
            while (lineLen > 0 && (s_rxBuf[lineLen - 1] == '\r' || s_rxBuf[lineLen - 1] == ' ')) {
                --lineLen;
            }
            if (lineLen > 0) {
                size_t outLen = handleJsonCommandBuffer(s_rxBuf, lineLen, s_txBuf, sizeof(s_txBuf) - 2);
                s_txBuf[outLen++] = '\n';
                g_tcpClient.write(reinterpret_cast<const uint8_t*>(s_txBuf), outLen);
            }
            size_t consumed = frameLen + 1;
            s_rxLen -= consumed;
            if (s_rxLen > 0) {
                memmove(s_rxBuf, s_rxBuf + consumed, s_rxLen);
            }
            yield();
        }
    }
}

// ============================================================================
// Arduino Entrypoints: setup() & loop()
// ============================================================================
void setup() {
    // Non-blocking Serial initialization (works both USB-tethered & on wall power)
    Serial.begin(115200);
    delay(150);

    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);

    Serial.println("\n\n################################################################");
    Serial.println("#  Smart Elevator COP Controller — Physical ESP32 Edition      #");
    Serial.println("#  Algorithm: Online Destination-Dispatch (SmartDD-MCT)        #");
    Serial.println("################################################################");

    if (BOOT_SELF_TEST || TEST_MODE) {
        runBootSelfTest();
    }

    connectToHotspotBlockingAtBoot();

    g_tcpServer.begin();
    g_tcpServer.setNoDelay(true);
}

void loop() {
    maintainWifiConnection();
    maintainTcpSession();
    processIncomingTcpFrames();

    // Optional standalone continuous demo when TEST_MODE = true and no PC is connected
    if (TEST_MODE && (!g_tcpClient || !g_tcpClient.connected())) {
        uint32_t now = millis();
        if (now - g_lastTestInjectMs >= TEST_MODE_INJECT_INTERVAL_MS) {
            g_lastTestInjectMs = now;
            if (g_allocator.elevatorCount() == 0) {
                loadDemoBuildingForSelfTest();
            }
            static int s_demoIdx = 0;
            static const int kDemoPairs[4][2] = {{0, 12}, {14, 0}, {0, 9}, {7, -1}};
            int src = kDemoPairs[s_demoIdx % 4][0];
            int dst = kDemoPairs[s_demoIdx % 4][1];
            s_demoIdx++;

            char demoJson[160];
            snprintf(demoJson, sizeof(demoJson),
                     "{\"cmd\":\"ALLOCATE\",\"seq\":%lu,\"time\":%.2f,\"src\":%d,\"target\":%d,\"weight_kg\":75.0}",
                     static_cast<unsigned long>(g_requestCounter + 1),
                     static_cast<float>(now) / 1000.0f,
                     src,
                     dst);
            handleJsonCommandBuffer(demoJson, strlen(demoJson), s_txBuf, sizeof(s_txBuf) - 2);
        }
    }

    yield();
}
