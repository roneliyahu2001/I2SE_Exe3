#pragma once

// ============================================================================
// Shared Wire Protocol Definitions — PC Simulator <-> ESP32 Microcontroller
// ============================================================================

namespace smart_elevator {

// WiFi TCP JSON server configuration
static constexpr uint16_t kDefaultTcpPort = 8765;
static constexpr const char* kDefaultSoftApSsid = "SmartElevator-ESP32";
static constexpr const char* kDefaultSoftApPass = "elevator1234";

// BLE GATT Service & Characteristic UUIDs (must match src/allocators/esp32_allocator.py)
static constexpr const char* kBleDeviceName      = "SmartElevator-ESP32";
static constexpr const char* kBleServiceUuid     = "4fafc201-1fb5-459e-8fcc-c5c9c331914b";
static constexpr const char* kBleWriteCharUuid   = "beb5483e-36e1-4688-b7f5-ea07361b26a8";
static constexpr const char* kBleNotifyCharUuid  = "cba1d466-344c-4be3-ab3f-189f80dd7518";
static constexpr uint16_t    kBlePreferredMtu    = 512;
static constexpr size_t      kBleMaxChunkBytes   = 115;

// Compact BLE frame prefixes (<120 bytes per write, MTU-safe):
//   I:<min_f>,<max_f>,<lobby>
//   E:<id>,<spd*10>,<open*10>,<close*10>,<start*10>,<stop*10>,<cap>,<max_w>,<min_f>,<max_f>,<init_f>
//   S:<id>,<floor*10>,<state_code>,<dir>,<onboard_cnt>,<stops_slash_or_dash>;...
//   A:<req_id>,<src>,<target>,<time>

// Protocol JSON command tags
static constexpr const char* kCmdInit     = "INIT";
static constexpr const char* kCmdState    = "STATE";
static constexpr const char* kCmdAllocate = "ALLOCATE";
static constexpr const char* kCmdPing     = "PING";

// Static capacity limits for deterministic embedded memory footprint
static constexpr int kMaxElevators = 12;
static constexpr int kMaxStops     = 24;
static constexpr int kMaxCalls     = 32;

}  // namespace smart_elevator
