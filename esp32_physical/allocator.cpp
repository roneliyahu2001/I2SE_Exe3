#include "allocator.h"

#ifdef ARDUINO
#include <Arduino.h>
#endif

#include <cmath>
#include <limits>

namespace smart_elevator {

static inline void maybeFeedWatchdog(uint32_t startUs) {
#ifdef ARDUINO
    // Only yield if an unusually heavy allocation exceeds 5 ms (zero overhead on fast <1 ms calls)
    if (static_cast<uint32_t>(micros() - startUs) > 5000U) {
        yield();
    }
#else
    (void)startUs;
#endif
}

static inline int fastRoundFloor(float f) {
    return static_cast<int>(f >= 0.0f ? (f + 0.5f) : (f - 0.5f));
}

void SmartElevatorAllocator::configureBuilding(
    int min_floor,
    int max_floor,
    int lobby_floor,
    const ElevatorSnapshot* elevators,
    uint8_t count) {
    min_floor_ = min_floor;
    max_floor_ = max_floor;
    lobby_floor_ = lobby_floor;
    elevator_count_ = (count > kMaxElevators) ? static_cast<uint8_t>(kMaxElevators) : count;
    for (uint8_t i = 0; i < elevator_count_; ++i) {
        elevators_[i] = elevators[i];
        elevators_[i].precomputeKinematics();
    }
    recent_head_ = 0;
    recent_count_ = 0;
    traffic_mode_ = TrafficMode::MIXED;
}

void SmartElevatorAllocator::resetBuilding(int min_floor, int max_floor, int lobby_floor) {
    min_floor_ = min_floor;
    max_floor_ = max_floor;
    lobby_floor_ = lobby_floor;
    elevator_count_ = 0;
    recent_head_ = 0;
    recent_count_ = 0;
    traffic_mode_ = TrafficMode::MIXED;
}

void SmartElevatorAllocator::upsertElevator(const ElevatorSnapshot& elev) {
    for (uint8_t i = 0; i < elevator_count_; ++i) {
        if (elevators_[i].id == elev.id) {
            elevators_[i] = elev;
            elevators_[i].precomputeKinematics();
            return;
        }
    }
    if (elevator_count_ < kMaxElevators) {
        elevators_[elevator_count_] = elev;
        elevators_[elevator_count_].precomputeKinematics();
        elevator_count_++;
    }
}

void SmartElevatorAllocator::updateDynamicState(
    int elevator_id,
    float current_floor,
    int8_t direction,
    uint8_t state_code,
    bool is_moving,
    float door_timer,
    float remaining_door_time,
    const FixedRoute& route_stops,
    const CallInfo* onboard, uint8_t onboard_count,
    const CallInfo* waiting, uint8_t waiting_count) {
    for (uint8_t i = 0; i < elevator_count_; ++i) {
        if (elevators_[i].id == elevator_id) {
            ElevatorSnapshot& e = elevators_[i];
            e.current_floor = current_floor;
            e.direction = direction;
            e.state_code = state_code;
            e.is_moving = is_moving;
            e.door_timer = door_timer;
            e.remaining_door_time = remaining_door_time;
            e.route = route_stops;

            e.onboard_count = (onboard_count > kMaxCalls) ? static_cast<uint8_t>(kMaxCalls) : onboard_count;
            for (uint8_t k = 0; k < e.onboard_count; ++k) {
                e.onboard[k] = onboard[k];
            }

            e.waiting_count = (waiting_count > kMaxCalls) ? static_cast<uint8_t>(kMaxCalls) : waiting_count;
            for (uint8_t k = 0; k < e.waiting_count; ++k) {
                e.waiting[k] = waiting[k];
            }
            return;
        }
    }
}

void SmartElevatorAllocator::recordAndDetectTrafficMode(float current_time, int src, int target) {
    // Push into ring buffer (evict oldest if full)
    if (recent_count_ == kMaxRecentCalls) {
        recent_head_ = static_cast<uint16_t>((recent_head_ + 1U) % kMaxRecentCalls);
        recent_count_--;
    }
    uint16_t tail = static_cast<uint16_t>((recent_head_ + recent_count_) % kMaxRecentCalls);
    recent_calls_[tail] = {current_time, static_cast<int16_t>(src), static_cast<int16_t>(target)};
    recent_count_++;

    // Evict calls older than 90s rolling window (exact match with Python smart_dd.py)
    while (recent_count_ > 0 && (current_time - recent_calls_[recent_head_].time) > kTrafficWindowSec) {
        recent_head_ = static_cast<uint16_t>((recent_head_ + 1U) % kMaxRecentCalls);
        recent_count_--;
    }

    if (recent_count_ < 5) {
        return;
    }

    int up_from_lobby = 0;
    int down_to_lobby = 0;
    for (uint16_t k = 0; k < recent_count_; ++k) {
        const RecentCall& rc = recent_calls_[(recent_head_ + k) % kMaxRecentCalls];
        if (rc.src <= lobby_floor_ && rc.target > lobby_floor_) {
            up_from_lobby++;
        }
        if (rc.src > lobby_floor_ && rc.target <= lobby_floor_) {
            down_to_lobby++;
        }
    }

    const float inv_total = 1.0f / static_cast<float>(recent_count_);
    if (static_cast<float>(up_from_lobby) * inv_total >= 0.58f) {
        traffic_mode_ = TrafficMode::UP_PEAK;
    } else if (static_cast<float>(down_to_lobby) * inv_total >= 0.58f) {
        traffic_mode_ = TrafficMode::DOWN_PEAK;
    } else {
        traffic_mode_ = TrafficMode::MIXED;
    }
}

float SmartElevatorAllocator::simulateRouteCost(
    const ElevatorSnapshot& elev,
    const FixedRoute& route,
    const CallInfo* onboard, uint8_t onboard_count,
    const CallInfo* waiting, uint8_t waiting_count,
    float current_time,
    float max_allowed_cost,
    float* new_call_wait_out) const {
    struct ActiveRider {
        int16_t target;
        float weight_kg;
        float call_time;
    };

    struct PendingCall {
        int16_t src;
        int16_t target;
        float call_time;
        float weight_kg;
        bool is_new;
    };

    // Flat stack arrays — ZERO heap allocations!
    ActiveRider active_onboard[kMaxCalls * 2];
    uint8_t active_count = 0;
    for (uint8_t i = 0; i < onboard_count && active_count < (kMaxCalls * 2); ++i) {
        active_onboard[active_count++] = {onboard[i].target, onboard[i].weight_kg, onboard[i].time};
    }

    PendingCall pending[kMaxCalls + 1];
    uint8_t pending_count = 0;
    for (uint8_t i = 0; i < waiting_count && pending_count < (kMaxCalls + 1); ++i) {
        pending[pending_count++] = {
            waiting[i].src,
            waiting[i].target,
            waiting[i].time,
            waiting[i].weight_kg,
            (i + 1U == waiting_count)
        };
    }

    float total_cost = 0.0f;
    int overload_events = 0;
    int stops_executed = 0;

    auto processFloorService = [&](int service_floor, float service_time) {
        // 1. Disembark riders targeting service_floor (in-place array compaction)
        uint8_t write_onb = 0;
        float cur_weight = 0.0f;
        for (uint8_t i = 0; i < active_count; ++i) {
            if (active_onboard[i].target == service_floor) {
                float journey = service_time - active_onboard[i].call_time;
                if (journey > 0.0f) {
                    total_cost += kJourneyWeight * journey;
                }
            } else {
                cur_weight += active_onboard[i].weight_kg;
                active_onboard[write_onb++] = active_onboard[i];
            }
        }
        active_count = write_onb;

        // 2. Board waiting passengers originating at service_floor respecting capacity & load cell
        uint8_t write_pend = 0;
        for (uint8_t i = 0; i < pending_count; ++i) {
            const PendingCall& c = pending[i];
            if (c.src == service_floor) {
                if (static_cast<int>(active_count) + 1 <= elev.capacity_passengers &&
                    cur_weight + c.weight_kg <= elev.max_weight_kg + 1e-4f) {
                    float wait = service_time - c.call_time;
                    if (wait < 0.0f) wait = 0.0f;
                    total_cost += kWaitWeight * wait;
                    if (wait > kAgingThresholdSec) {
                        float excess = wait - kAgingThresholdSec;
                        total_cost += kAgingWeight * (excess * excess);
                    }
                    if (c.is_new && new_call_wait_out != nullptr) {
                        *new_call_wait_out = wait;
                    }
                    if (active_count < (kMaxCalls * 2)) {
                        active_onboard[active_count++] = {c.target, c.weight_kg, c.call_time};
                        cur_weight += c.weight_kg;
                    }
                } else {
                    overload_events++;
                    pending[write_pend++] = c;
                }
            } else {
                pending[write_pend++] = c;
            }
        }
        pending_count = write_pend;
    };

    float pos = elev.current_floor;
    bool already_moving = elev.is_moving;
    float t = current_time;
    uint8_t route_start = 0;

    // Exact parity with Python smart_dd.py: account for active DOOR_OPENING / DOOR_OPEN cycle
    if (elev.state_code == kStateDoorOpening) {
        int cur_f = fastRoundFloor(elev.current_floor);
        float service_t = current_time + (elev.door_timer > 0.0f ? elev.door_timer : 0.0f);
        processFloorService(cur_f, service_t);
        stops_executed++;
        pos = static_cast<float>(cur_f);
        t = service_t + elev.dwell_plus_close;
        if (route.len > 0 && route.stops[0] == cur_f) {
            route_start = 1;
        }
    } else if (elev.state_code == kStateDoorOpen) {
        int cur_f = fastRoundFloor(elev.current_floor);
        processFloorService(cur_f, current_time);
        pos = static_cast<float>(cur_f);
        t = current_time + (elev.door_timer > 0.0f ? elev.door_timer : 0.0f) + elev.close_time;
        if (route.len > 0 && route.stops[0] == cur_f) {
            route_start = 1;
        }
    } else {
        t = current_time + elev.remaining_door_time;
    }

    for (uint8_t idx = route_start; idx < route.len; ++idx) {
        int floor = route.stops[idx];
        float dist = std::fabs(static_cast<float>(floor) - pos);
        if (dist > 1e-4f) {
            bool same_dir = false;
            if (idx == route_start && already_moving) {
                if ((elev.direction > 0 && static_cast<float>(floor) > pos) ||
                    (elev.direction < 0 && static_cast<float>(floor) < pos)) {
                    same_dir = true;
                }
            }
            float start_cost = same_dir ? 0.0f : elev.start_time;
            // Precomputed inv_speed avoids costly soft-FP division on ESP32-C6
            t += start_cost + (dist * elev.inv_speed) + elev.stop_time;
            pos = static_cast<float>(floor);
            already_moving = false;
        }

        t += elev.open_time;
        stops_executed++;
        processFloorService(floor, t);

        // Exact lossless branch-and-bound early exit:
        // All remaining terms (future wait/journey/stops/unserved) are strictly >= 0.
        // Return +inf (never max_allowed_cost!) so float32 rounding of (max_allowed_cost - base_cost)
        // can NEVER falsely appear smaller than global_marginal_cap.
        if ((total_cost + kStopPenalty * static_cast<float>(stops_executed)) > max_allowed_cost + 1e-3f) {
            return std::numeric_limits<float>::infinity();
        }

        if (idx + 1U < route.len) {
            t += elev.dwell_plus_close;
        }
    }

    int unserved = static_cast<int>(active_count) + static_cast<int>(pending_count);
    if (unserved > 0 || overload_events > 0) {
        total_cost += kUnservedPenalty * static_cast<float>(unserved + overload_events);
    }
    total_cost += kStopPenalty * static_cast<float>(stops_executed);
    return total_cost;
}

uint16_t SmartElevatorAllocator::generateCandidates(
    const ElevatorSnapshot& elev,
    int src,
    int target,
    FixedRoute* out_candidates,
    uint16_t max_candidates) const {
    const FixedRoute& base = elev.route;
    const uint8_t n = base.len;
    uint16_t count = 0;

    auto pushUnique = [&](const FixedRoute& cand) {
        if (count >= max_candidates) return;
        for (uint16_t k = 0; k < count; ++k) {
            if (out_candidates[k].equals(cand)) return;
        }
        out_candidates[count++] = cand;
    };

    auto insertAt = [](const FixedRoute& r, uint8_t idx, int16_t val) -> FixedRoute {
        FixedRoute res;
        uint8_t limit = (r.len < kMaxStops) ? r.len : static_cast<uint8_t>(kMaxStops - 1);
        if (idx > limit) idx = limit;
        for (uint8_t k = 0; k < idx; ++k) res.stops[k] = r.stops[k];
        res.stops[idx] = val;
        for (uint8_t k = idx; k < limit; ++k) res.stops[k + 1] = r.stops[k];
        res.len = static_cast<uint8_t>(limit + 1);
        return res;
    };

    // 1. Direct target-only insertions if doors are opening/open right at call.src
    if ((elev.state_code == kStateDoorOpening || elev.state_code == kStateDoorOpen) &&
        fastRoundFloor(elev.current_floor) == src) {
        uint8_t max_j = (n < 10) ? n : 10;
        for (uint8_t j = 0; j <= max_j; ++j) {
            if ((j < n && base.stops[j] == target) || (j > 0 && base.stops[j - 1] == target)) {
                pushUnique(base);
            } else {
                pushUnique(insertAt(base, j, static_cast<int16_t>(target)));
            }
        }
    }

    // 2. Respect mid-flight commitment (do not prepend stop behind moving cabin)
    uint8_t min_insert = 0;
    if (elev.state_code == kStateMoving && n > 0) {
        if ((elev.direction > 0 && static_cast<float>(src) <= elev.current_floor + 0.15f) ||
            (elev.direction < 0 && static_cast<float>(src) >= elev.current_floor - 0.15f)) {
            min_insert = 1;
        }
    }

    uint8_t max_n = (n < 10) ? n : 10;
    for (uint8_t i = min_insert; i <= max_n; ++i) {
        FixedRoute with_src;
        uint8_t src_pos = i;
        if (i < n && base.stops[i] == src) {
            with_src = base;
            src_pos = i;
        } else if (i > 0 && base.stops[i - 1] == src) {
            with_src = base;
            src_pos = static_cast<uint8_t>(i - 1);
        } else {
            with_src = insertAt(base, i, static_cast<int16_t>(src));
            src_pos = i;
        }

        uint8_t m = with_src.len;
        uint8_t max_j = (m < static_cast<uint8_t>(src_pos + 10)) ? m : static_cast<uint8_t>(src_pos + 10);
        for (uint8_t j = static_cast<uint8_t>(src_pos + 1); j <= max_j; ++j) {
            if ((j < m && with_src.stops[j] == target) || (j > 0 && with_src.stops[j - 1] == target)) {
                pushUnique(with_src);
            } else {
                pushUnique(insertAt(with_src, j, static_cast<int16_t>(target)));
            }
        }
    }

    // 3. Guaranteed tail-append fallback
    FixedRoute tail = base;
    if (tail.len == 0 || tail.stops[tail.len - 1] != src) {
        tail.push(static_cast<int16_t>(src));
    }
    if (tail.len == 0 || tail.stops[tail.len - 1] != target) {
        tail.push(static_cast<int16_t>(target));
    }
    pushUnique(tail);

    return count;
}

float SmartElevatorAllocator::groupingAdjustment(
    const ElevatorSnapshot& elev,
    int src,
    int target,
    int eligible_count,
    int rank_idx) const {
    float adj = 0.0f;
    bool exact_target = false;
    bool near_target = false;
    bool same_src_dir = false;
    const int call_dir = (target > src) ? 1 : -1;

    for (uint8_t i = 0; i < elev.onboard_count; ++i) {
        int t = elev.onboard[i].target;
        if (t == target) {
            exact_target = true;
        } else if (t - target == 1 || target - t == 1) {
            near_target = true;
        }
    }
    for (uint8_t i = 0; i < elev.waiting_count; ++i) {
        int t = elev.waiting[i].target;
        if (t == target) {
            exact_target = true;
        } else if (t - target == 1 || target - t == 1) {
            near_target = true;
        }
        int c_dir = (elev.waiting[i].target > elev.waiting[i].src) ? 1 : -1;
        if (elev.waiting[i].src == src && c_dir == call_dir) {
            same_src_dir = true;
        }
    }

    if (exact_target) {
        adj -= kGroupingBonus;
    } else if (near_target) {
        adj -= kNearGroupingBonus;
    }
    if (same_src_dir) {
        adj -= kNearGroupingBonus;
    }

    // Dynamic Up-Peak Sector Affinity (exact match with Python smart_dd.py: * 1.4f, up_peak only!)
    if (traffic_mode_ == TrafficMode::UP_PEAK &&
        src == lobby_floor_ &&
        target > lobby_floor_ &&
        eligible_count >= 2) {
        int span = max_floor_ - lobby_floor_;
        if (span < 1) span = 1;
        float sector_w = static_cast<float>(span) / static_cast<float>(eligible_count);
        int ideal = static_cast<int>(static_cast<float>(target - lobby_floor_ - 1) /
                                     (sector_w > 1e-6f ? sector_w : 1e-6f));
        if (ideal >= eligible_count) ideal = eligible_count - 1;
        if (ideal < 0) ideal = 0;
        int sector_dist = (rank_idx >= ideal) ? (rank_idx - ideal) : (ideal - rank_idx);
        adj += static_cast<float>(sector_dist) * kSectorWeight;
    }
    return adj;
}

AllocationDecision SmartElevatorAllocator::allocate(
    float current_time,
    int src,
    int target,
    float weight_kg) {
    AllocationDecision best;
    best.marginal_cost = std::numeric_limits<float>::infinity();

    // Input safety guards
    if (src == target || current_time < 0.0f || weight_kg <= 0.0f) {
        return best;
    }

    recordAndDetectTrafficMode(current_time, src, target);

    const ElevatorSnapshot* eligible[kMaxElevators];
    int n_elig = 0;
    for (uint8_t i = 0; i < elevator_count_; ++i) {
        const ElevatorSnapshot& e = elevators_[i];
        if (src >= e.min_floor && src <= e.max_floor &&
            target >= e.min_floor && target <= e.max_floor &&
            weight_kg <= e.max_weight_kg + 1e-3f) {
            eligible[n_elig++] = &e;
        }
    }
    if (n_elig == 0) {
        return best;
    }

#ifdef ARDUINO
    uint32_t allocStartUs = micros();
#else
    uint32_t allocStartUs = 0;
#endif

    const CallInfo new_call{static_cast<int16_t>(src), static_cast<int16_t>(target), current_time, weight_kg};
    const float kInf = std::numeric_limits<float>::infinity();

    // Reused static BSS buffers across all candidate elevators (ZERO heap & ZERO stack-overflow risk!)
    static FixedRoute candidates[kMaxCandidates];
    static CallInfo combined_waiting[kMaxCalls + 1];

    for (int rank = 0; rank < n_elig; ++rank) {
        maybeFeedWatchdog(allocStartUs);

        const ElevatorSnapshot& elev = *eligible[rank];
        const float grouping_adj = groupingAdjustment(elev, src, target, n_elig, rank);

        const float base_cost = simulateRouteCost(
            elev, elev.route,
            elev.onboard, elev.onboard_count,
            elev.waiting, elev.waiting_count,
            current_time, kInf, nullptr);

        uint8_t comb_count = elev.waiting_count;
        if (comb_count > kMaxCalls) comb_count = static_cast<uint8_t>(kMaxCalls);
        for (uint8_t k = 0; k < comb_count; ++k) {
            combined_waiting[k] = elev.waiting[k];
        }
        combined_waiting[comb_count++] = new_call;

        const uint16_t n_cand = generateCandidates(elev, src, target, candidates, kMaxCandidates);

        float elev_best_marginal = kInf;
        float elev_best_wait = 0.0f;
        FixedRoute elev_best_route;
        bool has_better = false;

        // Global branch-and-bound ceiling for this elevator's marginal cost:
        // Any candidate whose marginal >= (best.marginal_cost - grouping_adj) cannot beat `best`.
        float global_marginal_cap = std::isfinite(best.marginal_cost)
            ? (best.marginal_cost - grouping_adj)
            : kInf;

        for (uint16_t cIdx = 0; cIdx < n_cand; ++cIdx) {
            float marginal_cap = (elev_best_marginal < global_marginal_cap)
                ? elev_best_marginal
                : global_marginal_cap;
            float max_new_cost = std::isfinite(marginal_cap) ? (base_cost + marginal_cap) : kInf;

            float cand_wait = 0.0f;
            float new_cost = simulateRouteCost(
                elev, candidates[cIdx],
                elev.onboard, elev.onboard_count,
                combined_waiting, comb_count,
                current_time, max_new_cost, &cand_wait);

            float marginal = new_cost - base_cost;
            if (marginal < elev_best_marginal && marginal < global_marginal_cap) {
                elev_best_marginal = marginal;
                elev_best_wait = cand_wait;
                elev_best_route = candidates[cIdx];
                has_better = true;
            }
        }

        if (has_better) {
            float total_score = elev_best_marginal + grouping_adj;
            if (total_score < best.marginal_cost) {
                best.elevator_id = elev.id;
                best.estimated_wait = elev_best_wait;
                best.marginal_cost = total_score;
                best.planned_route = elev_best_route;
            }
        }
    }

    return best;
}

}  // namespace smart_elevator
