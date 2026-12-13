#pragma once

#include <cstddef>
#include <cstdint>

// ============================================================================
// Shared Wire Protocol Definitions — Physical ESP32 <-> PC Simulator
// ============================================================================

namespace smart_elevator {

// Default TCP port shared between PC Simulator and ESP32
static constexpr uint16_t kDefaultTcpPort = 8765;

// Protocol JSON command tags
static constexpr const char* kCmdInit     = "INIT";
static constexpr const char* kCmdState    = "STATE";
static constexpr const char* kCmdAllocate = "ALLOCATE";
static constexpr const char* kCmdPing     = "PING";

// Elevator dynamic state codes matching Python ElevatorState enum
static constexpr uint8_t kStateIdle        = 0;
static constexpr uint8_t kStateMoving      = 1;
static constexpr uint8_t kStateDoorOpening = 2;
static constexpr uint8_t kStateDoorOpen    = 3;
static constexpr uint8_t kStateDoorClosing = 4;

// Fixed buffer & capacity bounds to prevent heap fragmentation on ESP32 SRAM
static constexpr int      kMaxElevators   = 12;
static constexpr int      kMaxStops       = 64;
static constexpr int      kMaxCalls       = 48;
static constexpr uint16_t kMaxCandidates  = 144;
static constexpr uint16_t kMaxRecentCalls = 128;
static constexpr size_t   kRxBufferBytes  = 8192;
static constexpr size_t   kTxBufferBytes  = 1024;

}  // namespace smart_elevator
