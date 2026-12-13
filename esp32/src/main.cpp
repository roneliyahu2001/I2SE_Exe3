// ============================================================================
// Smart Elevator Allocation System — ESP32 Firmware (WiFi TCP + BLE GATT)
// Course: Introduction to Software Engineering (OOP/OOD) — Ex3
// ============================================================================

#include <Arduino.h>
#include <ArduinoJson.h>
#include <cstring>
#include <esp_timer.h>

#include "allocator.h"
#include "protocol.h"

#ifndef COMM_MODE_WIFI
#define COMM_MODE_WIFI 1
#endif

#ifndef COMM_MODE_BLE
#define COMM_MODE_BLE 0
#endif

#if COMM_MODE_WIFI
#include <WiFi.h>
// Station WiFi credentials: defaults to "Wokwi-GUEST" for instant Wokwi simulation;
// on physical ESP32 hardware, if STA is unreachable it automatically falls back to SoftAP.
#ifndef WIFI_STA_SSID_DEFAULT
#define WIFI_STA_SSID_DEFAULT "Wokwi-GUEST"
#endif
#ifndef WIFI_STA_PASS_DEFAULT
#define WIFI_STA_PASS_DEFAULT ""
#endif
static const char* WIFI_STA_SSID = WIFI_STA_SSID_DEFAULT;
static const char* WIFI_STA_PASS = WIFI_STA_PASS_DEFAULT;
WiFiServer tcpServer(smart_elevator::kDefaultTcpPort);
WiFiClient tcpClient;
#endif

#if COMM_MODE_BLE
#include <NimBLEDevice.h>
NimBLECharacteristic* g_notifyChar = nullptr;
#endif

using namespace smart_elevator;

static SmartElevatorAllocator g_allocator;
static constexpr int kStatusLedPin = 2;

// Pre-allocated static buffers & JSON documents to eliminate per-request heap churn
static JsonDocument s_reqDoc;
static JsonDocument s_respDoc;
static char s_rxBuf[8192];
static size_t s_rxLen = 0;
static char s_txBuf[1024];
static std::vector<int> s_stopsScratch;
static std::vector<CallInfo> s_onboardScratch;
static std::vector<CallInfo> s_waitingScratch;

static void parseRiderArray(JsonArray arr, std::vector<CallInfo>& out) {
    out.clear();
    for (JsonVariant v : arr) {
        if (v.is<JsonArray>()) {
            JsonArray tupleArr = v.as<JsonArray>();
            out.push_back({
                tupleArr[0] | 0,
                tupleArr[1] | 0,
                tupleArr[2] | 0.0f,
                tupleArr[3] | 75.0f
            });
        } else {
            JsonObject obj = v.as<JsonObject>();
            out.push_back({
                obj["src"] | 0,
                obj["target"] | 0,
                obj["time"] | 0.0f,
                obj["weight_kg"] | 75.0f
            });
        }
    }
}

static void applyElevatorsStateJson(JsonArray elevArr) {
    for (JsonObject eo : elevArr) {
        int eid = eo["id"] | 0;
        float cur_f = !eo["current_floor"].isNull() ? eo["current_floor"].as<float>() : (eo["f"] | 0.0f);
        int dir = !eo["direction"].isNull() ? eo["direction"].as<int>() : (eo["d"] | 0);
        bool moving = !eo["is_moving"].isNull() ? eo["is_moving"].as<bool>() : ((eo["m"] | 0) != 0);
        float rem_door = !eo["remaining_door_time"].isNull() ? eo["remaining_door_time"].as<float>() : (eo["rd"] | 0.0f);

        s_stopsScratch.clear();
        JsonArray stopsArr = !eo["route_stops"].isNull() ? eo["route_stops"].as<JsonArray>() : eo["s"].as<JsonArray>();
        for (int sf : stopsArr) {
            s_stopsScratch.push_back(sf);
        }

        JsonArray onbArr = !eo["onboard"].isNull() ? eo["onboard"].as<JsonArray>() : eo["o"].as<JsonArray>();
        parseRiderArray(onbArr, s_onboardScratch);

        JsonArray waitArr = !eo["waiting"].isNull() ? eo["waiting"].as<JsonArray>() : eo["w"].as<JsonArray>();
        parseRiderArray(waitArr, s_waitingScratch);

        g_allocator.updateDynamicState(eid, cur_f, dir, moving, rem_door,
                                       s_stopsScratch, s_onboardScratch, s_waitingScratch);
    }
}

static size_t handleJsonCommandBuffer(const char* line, size_t len, char* outBuf, size_t outCap) {
    s_reqDoc.clear();
    s_respDoc.clear();

    DeserializationError err = deserializeJson(s_reqDoc, line, len);
    if (err) {
        s_respDoc["status"] = "ERROR";
        s_respDoc["error"] = err.c_str();
        return serializeJson(s_respDoc, outBuf, outCap);
    }

    if (!s_reqDoc["seq"].isNull()) {
        s_respDoc["seq"] = s_reqDoc["seq"].as<uint32_t>();
    }

    const char* cmd = s_reqDoc["cmd"] | "";

    if (strcmp(cmd, kCmdPing) == 0) {
        s_respDoc["status"] = "OK";
        s_respDoc["device"] = "ESP32-SmartElevator";
        s_respDoc["elevators"] = g_allocator.elevatorCount();
    } else if (strcmp(cmd, kCmdInit) == 0) {
        int min_f = s_reqDoc["min_floor"] | 0;
        int max_f = s_reqDoc["max_floor"] | 10;
        int lobby = s_reqDoc["lobby_floor"] | 0;

        std::vector<ElevatorSnapshot> elevs;
        for (JsonObject eo : s_reqDoc["elevators"].as<JsonArray>()) {
            ElevatorSnapshot snap;
            snap.id = eo["id"] | 0;
            snap.speed = eo["speed"] | 2.0f;
            snap.open_time = eo["open_time"] | 2.0f;
            snap.close_time = eo["close_time"] | 2.0f;
            snap.start_time = eo["start_time"] | 1.5f;
            snap.stop_time = eo["stop_time"] | 1.5f;
            snap.capacity_passengers = eo["capacity_passengers"] | 8;
            snap.max_weight_kg = eo["max_weight_kg"] | 640.0f;
            snap.min_floor = eo["min_floor"] | min_f;
            snap.max_floor = eo["max_floor"] | max_f;
            snap.current_floor = eo["initial_floor"] | static_cast<float>(lobby);
            elevs.push_back(std::move(snap));
        }

        g_allocator.configureBuilding(min_f, max_f, lobby, elevs);
        s_respDoc["status"] = "OK";
        s_respDoc["elevators"] = g_allocator.elevatorCount();
    } else if (strcmp(cmd, kCmdState) == 0) {
        applyElevatorsStateJson(s_reqDoc["elevators"].as<JsonArray>());
        s_respDoc["status"] = "OK";
    } else if (strcmp(cmd, kCmdAllocate) == 0) {
        if (!s_reqDoc["elevators"].isNull()) {
            applyElevatorsStateJson(s_reqDoc["elevators"].as<JsonArray>());
        }

        float call_t = s_reqDoc["time"] | -1.0f;
        int src = s_reqDoc["src"] | 0;
        int target = s_reqDoc["target"] | 0;
        float weight = s_reqDoc["weight_kg"] | 75.0f;

        if (src == target || call_t < 0.0f || weight <= 0.0f) {
            s_respDoc["status"] = "ERROR";
            s_respDoc["error"] = "Invalid ALLOCATE parameters (require src != target, time >= 0, weight > 0)";
            s_respDoc["elevator_id"] = -1;
        } else {
            digitalWrite(kStatusLedPin, HIGH);
            int64_t t_start = esp_timer_get_time();
            AllocationDecision dec = g_allocator.allocate(call_t, src, target, weight);
            int64_t compute_us = esp_timer_get_time() - t_start;
            digitalWrite(kStatusLedPin, LOW);

            s_respDoc["status"] = (dec.elevator_id >= 0) ? "OK" : "ERROR";
            if (dec.elevator_id < 0) {
                s_respDoc["error"] = "No eligible elevator can serve request";
            }
            s_respDoc["elevator_id"] = dec.elevator_id;
            s_respDoc["estimated_wait"] = dec.estimated_wait;
            s_respDoc["compute_us"] = compute_us;
            JsonArray routeArr = s_respDoc["route"].to<JsonArray>();
            for (int rf : dec.planned_route) {
                routeArr.add(rf);
            }
        }
    } else {
        s_respDoc["status"] = "ERROR";
        s_respDoc["error"] = "Unknown command";
    }

    return serializeJson(s_respDoc, outBuf, outCap);
}

#if COMM_MODE_BLE
static std::vector<String> splitString(const String& text, char delim) {
    std::vector<String> out;
    int start = 0;
    while (start <= text.length()) {
        int idx = text.indexOf(delim, start);
        if (idx < 0) {
            out.push_back(text.substring(start));
            break;
        }
        out.push_back(text.substring(start, idx));
        start = idx + 1;
    }
    return out;
}

static String handleCompactBleFrame(const String& frame) {
    // 1. Building Init Header: I:<min_f>,<max_f>,<lobby>
    if (frame.startsWith("I:")) {
        auto parts = splitString(frame.substring(2), ',');
        if (parts.size() >= 3) {
            g_allocator.resetBuilding(parts[0].toInt(), parts[1].toInt(), parts[2].toInt());
            return "OK,I";
        }
        return "ERR,BAD_INIT";
    }

    // 2. Elevator Config Chunk: E:<id>,<spd*10>,<open*10>,<close*10>,<start*10>,<stop*10>,<cap>,<max_w>,<min_f>,<max_f>,<init_f>
    if (frame.startsWith("E:")) {
        auto p = splitString(frame.substring(2), ',');
        if (p.size() >= 11) {
            ElevatorSnapshot snap;
            snap.id = p[0].toInt();
            snap.speed = p[1].toFloat() / 10.0f;
            snap.open_time = p[2].toFloat() / 10.0f;
            snap.close_time = p[3].toFloat() / 10.0f;
            snap.start_time = p[4].toFloat() / 10.0f;
            snap.stop_time = p[5].toFloat() / 10.0f;
            snap.capacity_passengers = p[6].toInt();
            snap.max_weight_kg = p[7].toFloat();
            snap.min_floor = p[8].toInt();
            snap.max_floor = p[9].toInt();
            snap.current_floor = p[10].toFloat();
            g_allocator.upsertElevator(snap);
            return "OK,E";
        }
        return "ERR,BAD_ELEV";
    }

    // 3. Compact Live State Sync: S:<id>,<floor*10>,<state_code>,<dir>,<onboard_cnt>,<stops_slash_or_dash>;...
    if (frame.startsWith("S:")) {
        auto records = splitString(frame.substring(2), ';');
        for (const auto& rec : records) {
            if (rec.length() == 0) continue;
            auto f = splitString(rec, ',');
            if (f.size() < 6) continue;
            int eid = f[0].toInt();
            float cur_floor = f[1].toFloat() / 10.0f;
            int state_code = f[2].toInt();
            int dir = f[3].toInt();
            int onboard_cnt = f[4].toInt();
            std::vector<int> stops;
            if (f[5] != "-" && f[5].length() > 0) {
                auto sp = splitString(f[5], '/');
                for (const auto& tok : sp) {
                    if (tok.length() > 0) stops.push_back(tok.toInt());
                }
            }
            g_allocator.updateCompactState(eid, cur_floor, state_code, dir, onboard_cnt, stops);
        }
        return "OK,S";
    }

    // 4. Compact Allocate Frame: A:<req_id>,<src>,<target>,<time>
    if (frame.startsWith("A:")) {
        auto p = splitString(frame.substring(2), ',');
        if (p.size() >= 4) {
            int src = p[1].toInt();
            int target = p[2].toInt();
            float t = p[3].toFloat();
            if (src == target || t < 0.0f) {
                return "ERR,INVALID_CALL";
            }
            digitalWrite(kStatusLedPin, HIGH);
            int64_t t0 = esp_timer_get_time();
            AllocationDecision dec = g_allocator.allocate(t, src, target, 75.0f);
            int64_t us = esp_timer_get_time() - t0;
            digitalWrite(kStatusLedPin, LOW);
            if (dec.elevator_id < 0) {
                return "ERR,NO_ELIGIBLE";
            }
            return String(dec.elevator_id) + "," + String(dec.estimated_wait, 2) + "," + String((long)us);
        }
        return "ERR,BAD_ALLOC";
    }

    return "ERR,UNKNOWN_FRAME";
}

class ElevatorBleCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pChar) override {
        std::string val = pChar->getValue();
        if (val.empty()) return;

        String payload(val.c_str());
        payload.trim();

        if (payload.startsWith("{")) {
            size_t n = handleJsonCommandBuffer(payload.c_str(), payload.length(), s_txBuf, sizeof(s_txBuf) - 1);
            s_txBuf[n] = '\0';
            if (g_notifyChar != nullptr) {
                g_notifyChar->setValue(reinterpret_cast<uint8_t*>(s_txBuf), n);
                g_notifyChar->notify();
            }
            return;
        }

        String reply = handleCompactBleFrame(payload);
        if (g_notifyChar != nullptr) {
            g_notifyChar->setValue(reply.c_str());
            g_notifyChar->notify();
        }
    }
};
#endif

void setup() {
    Serial.begin(115200);
    pinMode(kStatusLedPin, OUTPUT);
    digitalWrite(kStatusLedPin, LOW);

    s_stopsScratch.reserve(kMaxStops);
    s_onboardScratch.reserve(kMaxCalls);
    s_waitingScratch.reserve(kMaxCalls);

    Serial.println("\n[ESP32] Smart Elevator DD-MCT Controller Booting...");

#if COMM_MODE_WIFI
    if (strlen(WIFI_STA_SSID) > 0) {
        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);
        Serial.printf("[WiFi] Connecting to %s", WIFI_STA_SSID);
        int tries = 0;
        while (WiFi.status() != WL_CONNECTED && tries < 20) {
            delay(250);
            Serial.print(".");
            tries++;
        }
        Serial.println();
    }
    if (WiFi.status() == WL_CONNECTED) {
        WiFi.setSleep(false);
        Serial.printf("[WiFi] Connected! IP: %s:%u\n",
                      WiFi.localIP().toString().c_str(), kDefaultTcpPort);
    } else {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(kDefaultSoftApSsid, kDefaultSoftApPass);
        WiFi.setSleep(false);
        Serial.printf("[WiFi] SoftAP started (%s) IP: %s:%u\n",
                      kDefaultSoftApSsid, WiFi.softAPIP().toString().c_str(), kDefaultTcpPort);
    }
    tcpServer.begin();
    tcpServer.setNoDelay(true);
#endif

#if COMM_MODE_BLE
    NimBLEDevice::init(kBleDeviceName);
    NimBLEDevice::setMTU(kBlePreferredMtu);
    NimBLEServer* pServer = NimBLEDevice::createServer();
    NimBLEService* pService = pServer->createService(kBleServiceUuid);

    NimBLECharacteristic* writeChar = pService->createCharacteristic(
        kBleWriteCharUuid,
        NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
    );
    writeChar->setCallbacks(new ElevatorBleCallbacks());

    g_notifyChar = pService->createCharacteristic(
        kBleNotifyCharUuid,
        NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY
    );

    pService->start();
    NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
    pAdv->addServiceUUID(kBleServiceUuid);
    pAdv->start();
    Serial.printf("[BLE] Advertising GATT service as '%s'\n", kBleDeviceName);
#endif
}

void loop() {
#if COMM_MODE_WIFI
    if (tcpServer.hasClient()) {
        if (!tcpClient || !tcpClient.connected()) {
            if (tcpClient) {
                tcpClient.stop();
            }
            tcpClient = tcpServer.available();
            if (tcpClient) {
                tcpClient.setNoDelay(true);
                s_rxLen = 0;
            }
        } else {
            // Replace stale half-open client with newly connecting client
            WiFiClient incoming = tcpServer.available();
            if (incoming) {
                tcpClient.stop();
                tcpClient = incoming;
                tcpClient.setNoDelay(true);
                s_rxLen = 0;
            }
        }
    }

    while (tcpClient && tcpClient.connected()) {
        int avail = tcpClient.available();
        if (avail <= 0) {
            break;
        }
        if (s_rxLen >= sizeof(s_rxBuf) - 1) {
            // Guard against malformed oversized frame without newline
            s_rxLen = 0;
        }
        size_t space = sizeof(s_rxBuf) - 1 - s_rxLen;
        size_t toRead = static_cast<size_t>(avail) < space ? static_cast<size_t>(avail) : space;
        int got = tcpClient.read(reinterpret_cast<uint8_t*>(s_rxBuf + s_rxLen), toRead);
        if (got <= 0) {
            break;
        }
        s_rxLen += static_cast<size_t>(got);

        // Drain and answer all complete newline-delimited frames in s_rxBuf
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
                tcpClient.write(reinterpret_cast<const uint8_t*>(s_txBuf), outLen);
            }
            size_t consumed = frameLen + 1;
            s_rxLen -= consumed;
            if (s_rxLen > 0) {
                memmove(s_rxBuf, s_rxBuf + consumed, s_rxLen);
            }
        }
    }
#endif
    yield();
}