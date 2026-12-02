#pragma once

#include <cstdint>
#include <vector>

namespace smart_elevator {

struct CallInfo {
    int src = 0;
    int target = 0;
    float time = 0.0f;
    float weight_kg = 75.0f;
};

struct ElevatorSnapshot {
    int id = 0;
    float speed = 2.0f;
    float open_time = 2.0f;
    float close_time = 2.0f;
    float start_time = 1.5f;
    float stop_time = 1.5f;
    int capacity_passengers = 8;
    float max_weight_kg = 640.0f;
    int min_floor = 0;
    int max_floor = 10;

    // Live dynamic state synchronized via STATE frame
    float current_floor = 0.0f;
    int direction = 0;  // -1 DOWN, 0 IDLE, +1 UP
    bool is_moving = false;
    float remaining_door_time = 0.0f;
    std::vector<int> route_stops;
    std::vector<CallInfo> onboard;
    std::vector<CallInfo> waiting;
};

struct AllocationDecision {
    int elevator_id = -1;
    float estimated_wait = 0.0f;
    float marginal_cost = 0.0f;
    std::vector<int> planned_route;
};

/**
 * Deterministic C++ port of SmartDestinationDispatchAllocator (DD-MCT).
 * Designed for low-latency execution (<300 us) on ESP32 dual-core Xtensa LX6.
 */
class SmartElevatorAllocator {
public:
    SmartElevatorAllocator() = default;

    void configureBuilding(int min_floor, int max_floor, int lobby_floor,
                           const std::vector<ElevatorSnapshot>& elevators);

    void resetBuilding(int min_floor, int max_floor, int lobby_floor);
    void upsertElevator(const ElevatorSnapshot& elev);

    void updateDynamicState(int elevator_id, float current_floor, int direction,
                            bool is_moving, float remaining_door_time,
                            const std::vector<int>& route_stops,
                            const std::vector<CallInfo>& onboard,
                            const std::vector<CallInfo>& waiting);

    void updateCompactState(int elevator_id, float current_floor, int state_code,
                            int direction, int onboard_count,
                            const std::vector<int>& route_stops);

    AllocationDecision allocate(float current_time, int src, int target, float weight_kg = 75.0f);

    int elevatorCount() const { return static_cast<int>(elevators_.size()); }

private:
    float simulateRouteCost(const ElevatorSnapshot& elev,
                            const std::vector<int>& route,
                            const std::vector<CallInfo>& onboard,
                            const std::vector<CallInfo>& waiting,
                            float current_time,
                            float* new_call_wait_out = nullptr) const;

    std::vector<std::vector<int>> generateCandidates(const ElevatorSnapshot& elev,
                                                     int src, int target) const;

    float groupingAdjustment(const ElevatorSnapshot& elev, int src, int target,
                             int eligible_count, int rank_idx) const;

    int min_floor_ = 0;
    int max_floor_ = 10;
    int lobby_floor_ = 0;
    std::vector<ElevatorSnapshot> elevators_;

    // Tuned DD-MCT weights (matching Python SmartDestinationDispatchAllocator)
    float wait_weight_ = 0.65f;
    float journey_weight_ = 1.0f;
    float stop_penalty_ = 1.8f;
    float grouping_bonus_ = 4.5f;
    float near_grouping_bonus_ = 1.6f;
    float aging_threshold_sec_ = 25.0f;
    float aging_weight_ = 0.08f;
};

}  // namespace smart_elevator
