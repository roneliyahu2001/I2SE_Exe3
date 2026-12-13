#pragma once

#include <cstdint>
#include <cstring>

#include "protocol.h"

namespace smart_elevator {

enum class TrafficMode : uint8_t {
    MIXED     = 0,
    UP_PEAK   = 1,
    DOWN_PEAK = 2,
};

struct CallInfo {
    int16_t src = 0;
    int16_t target = 0;
    float time = 0.0f;
    float weight_kg = 75.0f;
};

struct FixedRoute {
    int16_t stops[kMaxStops];
    uint8_t len = 0;

    void clear() { len = 0; }

    bool push(int16_t floor) {
        if (len >= kMaxStops) return false;
        stops[len++] = floor;
        return true;
    }

    bool equals(const FixedRoute& other) const {
        if (len != other.len) return false;
        if (len == 0) return true;
        return std::memcmp(stops, other.stops, static_cast<size_t>(len) * sizeof(int16_t)) == 0;
    }
};

struct ElevatorSnapshot {
    int id = 0;
    float speed = 2.0f;
    float inv_speed = 0.5f;             // Precomputed 1.0f / speed (avoids soft-FP div on ESP32-C6)
    float open_time = 2.0f;
    float close_time = 2.0f;
    float start_time = 1.5f;
    float stop_time = 1.5f;
    float door_open_dwell_time = 0.2f;
    float dwell_plus_close = 2.2f;      // Precomputed door_open_dwell_time + close_time
    int capacity_passengers = 8;
    float max_weight_kg = 640.0f;
    int min_floor = 0;
    int max_floor = 10;

    // Live dynamic state synchronized from simulator on every ALLOCATE
    float current_floor = 0.0f;
    int8_t direction = 0;               // -1 DOWN, 0 IDLE, +1 UP
    uint8_t state_code = kStateIdle;    // 0..4 matching ElevatorState
    bool is_moving = false;
    float door_timer = 0.0f;            // Remaining timer of current door phase
    float remaining_door_time = 0.0f;
    FixedRoute route;
    CallInfo onboard[kMaxCalls];
    uint8_t onboard_count = 0;
    CallInfo waiting[kMaxCalls];
    uint8_t waiting_count = 0;

    void precomputeKinematics() {
        inv_speed = (speed > 1e-6f) ? (1.0f / speed) : 0.5f;
        dwell_plus_close = door_open_dwell_time + close_time;
    }
};

struct AllocationDecision {
    int elevator_id = -1;
    float estimated_wait = 0.0f;
    float marginal_cost = 0.0f;
    FixedRoute planned_route;
};

/**
 * Zero-heap, exact-parity C++17 port of Python SmartDestinationDispatchAllocator (SmartDD-MCT).
 * Optimized for ESP32-C6 (160 MHz RISC-V RV32IMAC, no hardware FPU):
 *   - Stack-allocated fixed arrays (zero std::vector / new / malloc in hot path)
 *   - Precomputed 1/speed & dwell+close constants
 *   - Lossless branch-and-bound early exit pruning
 *   - Exact 90-second rolling traffic-mode classifier + DOOR_OPENING/DOOR_OPEN modeling
 */
class SmartElevatorAllocator {
public:
    SmartElevatorAllocator() = default;

    void configureBuilding(int min_floor, int max_floor, int lobby_floor,
                           const ElevatorSnapshot* elevators, uint8_t count);

    void resetBuilding(int min_floor, int max_floor, int lobby_floor);
    void upsertElevator(const ElevatorSnapshot& elev);

    void updateDynamicState(int elevator_id,
                            float current_floor,
                            int8_t direction,
                            uint8_t state_code,
                            bool is_moving,
                            float door_timer,
                            float remaining_door_time,
                            const FixedRoute& route_stops,
                            const CallInfo* onboard, uint8_t onboard_count,
                            const CallInfo* waiting, uint8_t waiting_count);

    AllocationDecision allocate(float current_time, int src, int target, float weight_kg = 75.0f);

    int elevatorCount() const { return static_cast<int>(elevator_count_); }
    int minFloor() const { return min_floor_; }
    int maxFloor() const { return max_floor_; }
    int lobbyFloor() const { return lobby_floor_; }
    const ElevatorSnapshot* elevators() const { return elevators_; }
    TrafficMode trafficMode() const { return traffic_mode_; }
    const char* trafficModeName() const {
        switch (traffic_mode_) {
            case TrafficMode::UP_PEAK:   return "up_peak";
            case TrafficMode::DOWN_PEAK: return "down_peak";
            default:                     return "mixed";
        }
    }

private:
    struct RecentCall {
        float time = 0.0f;
        int16_t src = 0;
        int16_t target = 0;
    };

    void recordAndDetectTrafficMode(float current_time, int src, int target);

    float simulateRouteCost(const ElevatorSnapshot& elev,
                            const FixedRoute& route,
                            const CallInfo* onboard, uint8_t onboard_count,
                            const CallInfo* waiting, uint8_t waiting_count,
                            float current_time,
                            float max_allowed_cost,
                            float* new_call_wait_out = nullptr) const;

    uint16_t generateCandidates(const ElevatorSnapshot& elev,
                                int src, int target,
                                FixedRoute* out_candidates,
                                uint16_t max_candidates) const;

    float groupingAdjustment(const ElevatorSnapshot& elev,
                             int src, int target,
                             int eligible_count, int rank_idx) const;

    int min_floor_ = 0;
    int max_floor_ = 10;
    int lobby_floor_ = 0;
    ElevatorSnapshot elevators_[kMaxElevators];
    uint8_t elevator_count_ = 0;

    // Zero-heap ring buffer for 90s rolling traffic-mode detection
    RecentCall recent_calls_[kMaxRecentCalls];
    uint16_t recent_head_ = 0;
    uint16_t recent_count_ = 0;
    TrafficMode traffic_mode_ = TrafficMode::MIXED;

    // Exact DD-MCT weights (1:1 match with Python SmartDestinationDispatchAllocator)
    static constexpr float kWaitWeight        = 0.65f;
    static constexpr float kJourneyWeight     = 1.0f;
    static constexpr float kStopPenalty       = 1.8f;
    static constexpr float kGroupingBonus     = 4.5f;
    static constexpr float kNearGroupingBonus = 1.6f;
    static constexpr float kSectorWeight      = 1.4f;
    static constexpr float kAgingThresholdSec = 25.0f;
    static constexpr float kAgingWeight       = 0.08f;
    static constexpr float kUnservedPenalty   = 180.0f;
    static constexpr float kTrafficWindowSec  = 90.0f;
};

}  // namespace smart_elevator
