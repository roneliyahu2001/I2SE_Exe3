// ============================================================================
// Smart Elevator Allocation System — ESP32 Firmware (WiFi TCP + BLE GATT)
// Course: Introduction to Software Engineering (OOP/OOD) — Ex3
// ============================================================================

#include <Arduino.h>
#include <ArduinoJson.h>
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
// Optional Station WiFi credentials (leave empty to automatically launch SoftAP)
static const char* WIFI_STA_SSID = "";
static const char* WIFI_STA_PASS = "";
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

static String handleJsonCommand(const String& line) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, line);
    JsonDocument resp;

    if (err) {
        resp["status"] = "ERROR";
        resp["error"] = err.c_str();
        String out;
        serializeJson(resp, out);
        return out;
    }

    const char* cmd = doc["cmd"] | "";

    if (strcmp(cmd, kCmdPing) == 0) {
        resp["status"] = "OK";
        resp["device"] = "ESP32-SmartElevator";
        resp["elevators"] = g_allocator.elevatorCount();
    } else if (strcmp(cmd, kCmdInit) == 0) {
        int min_f = doc["min_floor"] | 0;
        int max_f = doc["max_floor"] | 10;
        int lobby = doc["lobby_floor"] | 0;

        std::vector<ElevatorSnapshot> elevs;
        for (JsonObject eo : doc["elevators"].as<JsonArray>()) {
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
        resp["status"] = "OK";
        resp["elevators"] = g_allocator.elevatorCount();
    } else if (strcmp(cmd, kCmdState) == 0) {
        for (JsonObject eo : doc["elevators"].as<JsonArray>()) {
            int eid = eo["id"] | 0;
            float cur_f = eo["current_floor"] | 0.0f;
            int dir = eo["direction"] | 0;
            bool moving = eo["is_moving"] | false;
            float rem_door = eo["remaining_door_time"] | 0.0f;

            std::vector<int> stops;
            for (int sf : eo["route_stops"].as<JsonArray>()) {
                stops.push_back(sf);
            }

            std::vector<CallInfo> onboard;
            for (JsonObject p : eo["onboard"].as<JsonArray>()) {
                onboard.push_back({
                    p["src"] | 0,
                    p["target"] | 0,
                    p["time"] | 0.0f,
                    p["weight_kg"] | 75.0f
                });
            }

            std::vector<CallInfo> waiting;
            for (JsonObject w : eo["waiting"].as<JsonArray>()) {
                waiting.push_back({
                    w["src"] | 0,
                    w["target"] | 0,
                    w["time"] | 0.0f,
                    w["weight_kg"] | 75.0f
                });
            }

            g_allocator.updateDynamicState(eid, cur_f, dir, moving, rem_door,
                                           stops, onboard, waiting);
        }
        resp["status"] = "OK";
    } else if (strcmp(cmd, kCmdAllocate) == 0) {
        float call_t = doc["time"] | -1.0f;
        int src = doc["src"] | 0;
        int target = doc["target"] | 0;
        float weight = doc["weight_kg"] | 75.0f;

        if (src == target || call_t < 0.0f || weight <= 0.0f) {
            resp["status"] = "ERROR";
            resp["error"] = "Invalid ALLOCATE parameters (require src != target, time >= 0, weight > 0)";
            resp["elevator_id"] = -1;
        } else {
            digitalWrite(kStatusLedPin, HIGH);
            int64_t t_start = esp_timer_get_time();
            AllocationDecision dec = g_allocator.allocate(call_t, src, target, weight);
            int64_t compute_us = esp_timer_get_time() - t_start;
            digitalWrite(kStatusLedPin, LOW);

            resp["status"] = (dec.elevator_id >= 0) ? "OK" : "ERROR";
            if (dec.elevator_id < 0) {
                resp["error"] = "No eligible elevator can serve request";
            }
            resp["elevator_id"] = dec.elevator_id;
            resp["estimated_wait"] = dec.estimated_wait;
            resp["compute_us"] = compute_us;
            JsonArray routeArr = resp["route"].to<JsonArray>();
            for (int rf : dec.planned_route) {
                routeArr.add(rf);
            }
        }
    } else {
        resp["status"] = "ERROR";
        resp["error"] = "Unknown command";
    }

    String out;
    serializeJson(resp, out);
    return out;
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

        String reply = payload.startsWith("{")
            ? handleJsonCommand(payload)
            : handleCompactBleFrame(payload);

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
    Serial.println("\n[ESP32] Smart Elevator DD-MCT Controller Booting...");

#if COMM_MODE_WIFI
    if (strlen(WIFI_STA_SSID) > 0) {
        WiFi.mode(WIFI_STA);
        WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);
        Serial.printf("[WiFi] Connecting to %s", WIFI_STA_SSID);
        int tries = 0;
        while (WiFi.status() != WL_CONNECTED && tries < 30) {
            delay(300);
            Serial.print(".");
            tries++;
        }
        Serial.println();
    }
    if (WiFi.status() == WL_CONNECTED) {
        Serial.printf("[WiFi] Connected! IP: %s:%u\n",
                      WiFi.localIP().toString().c_str(), kDefaultTcpPort);
    } else {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(kDefaultSoftApSsid, kDefaultSoftApPass);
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
    if (!tcpClient || !tcpClient.connected()) {
        tcpClient = tcpServer.available();
        if (tcpClient) {
            tcpClient.setNoDelay(true);
            Serial.println("[WiFi] PC Simulator connected.");
        }
    }

    if (tcpClient && tcpClient.connected() && tcpClient.available()) {
        String line = tcpClient.readStringUntil('\n');
        line.trim();
        if (line.length() > 0) {
            String response = handleJsonCommand(line);
            tcpClient.println(response);
        }
    }
#endif
    delay(1);
}
