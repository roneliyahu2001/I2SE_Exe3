#include "allocator.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace smart_elevator {

void SmartElevatorAllocator::configureBuilding(
    int min_floor,
    int max_floor,
    int lobby_floor,
    const std::vector<ElevatorSnapshot>& elevators) {
    min_floor_ = min_floor;
    max_floor_ = max_floor;
    lobby_floor_ = lobby_floor;
    elevators_ = elevators;
}

void SmartElevatorAllocator::resetBuilding(int min_floor, int max_floor, int lobby_floor) {
    min_floor_ = min_floor;
    max_floor_ = max_floor;
    lobby_floor_ = lobby_floor;
    elevators_.clear();
}

void SmartElevatorAllocator::upsertElevator(const ElevatorSnapshot& elev) {
    for (auto& existing : elevators_) {
        if (existing.id == elev.id) {
            existing = elev;
            return;
        }
    }
    elevators_.push_back(elev);
}

void SmartElevatorAllocator::updateCompactState(
    int elevator_id,
    float current_floor,
    int state_code,
    int direction,
    int onboard_count,
    const std::vector<int>& route_stops) {
    for (auto& e : elevators_) {
        if (e.id == elevator_id) {
            e.current_floor = current_floor;
            e.direction = direction;
            e.is_moving = (state_code == 1);
            e.remaining_door_time = (state_code >= 2) ? e.close_time : 0.0f;
            e.route_stops = route_stops;
            e.onboard.clear();
            e.waiting.clear();
            int fallback_target = route_stops.empty() ? static_cast<int>(std::round(current_floor)) : route_stops.front();
            for (int i = 0; i < onboard_count; ++i) {
                int tgt = (i < static_cast<int>(route_stops.size())) ? route_stops[i] : fallback_target;
                e.onboard.push_back({static_cast<int>(std::round(current_floor)), tgt, 0.0f, 75.0f});
            }
            return;
        }
    }
}

void SmartElevatorAllocator::updateDynamicState(
    int elevator_id,
    float current_floor,
    int direction,
    bool is_moving,
    float remaining_door_time,
    const std::vector<int>& route_stops,
    const std::vector<CallInfo>& onboard,
    const std::vector<CallInfo>& waiting) {
    for (auto& e : elevators_) {
        if (e.id == elevator_id) {
            e.current_floor = current_floor;
            e.direction = direction;
            e.is_moving = is_moving;
            e.remaining_door_time = remaining_door_time;
            e.route_stops = route_stops;
            e.onboard = onboard;
            e.waiting = waiting;
            return;
        }
    }
}

float SmartElevatorAllocator::simulateRouteCost(
    const ElevatorSnapshot& elev,
    const std::vector<int>& route,
    const std::vector<CallInfo>& onboard,
    const std::vector<CallInfo>& waiting,
    float current_time,
    float* new_call_wait_out) const {
    float t = current_time + elev.remaining_door_time;
    float pos = elev.current_floor;
    bool already_moving = elev.is_moving;

    struct ActiveRider {
        int target;
        float weight_kg;
        float call_time;
    };

    std::vector<ActiveRider> active_onboard;
    active_onboard.reserve(onboard.size() + waiting.size());
    for (const auto& p : onboard) {
        active_onboard.push_back({p.target, p.weight_kg, p.time});
    }

    struct PendingCall {
        int src;
        int target;
        float call_time;
        float weight_kg;
        bool is_new;
    };

    std::vector<PendingCall> pending;
    pending.reserve(waiting.size());
    for (size_t i = 0; i < waiting.size(); ++i) {
        pending.push_back({
            waiting[i].src,
            waiting[i].target,
            waiting[i].time,
            waiting[i].weight_kg,
            (i + 1 == waiting.size())
        });
    }

    float total_cost = 0.0f;
    int overload_events = 0;
    int stops_executed = 0;

    for (size_t idx = 0; idx < route.size(); ++idx) {
        int floor = route[idx];
        float dist = std::fabs(static_cast<float>(floor) - pos);
        if (dist > 1e-4f) {
            bool same_dir = false;
            if (idx == 0 && already_moving) {
                if ((elev.direction > 0 && floor > pos) ||
                    (elev.direction < 0 && floor < pos)) {
                    same_dir = true;
                }
            }
            float start_cost = same_dir ? 0.0f : elev.start_time;
            t += start_cost + (dist / elev.speed) + elev.stop_time;
            pos = static_cast<float>(floor);
            already_moving = false;
        }

        t += elev.open_time;
        stops_executed++;

        // 1. Disembark riders targeting this floor
        std::vector<ActiveRider> next_onboard;
        next_onboard.reserve(active_onboard.size());
        float cur_weight = 0.0f;
        for (const auto& r : active_onboard) {
            if (r.target == floor) {
                float journey = std::max(0.0f, t - r.call_time);
                total_cost += journey_weight_ * journey;
            } else {
                cur_weight += r.weight_kg;
                next_onboard.push_back(r);
            }
        }
        active_onboard.swap(next_onboard);

        // 2. Board waiting calls originating at this floor
        std::vector<PendingCall> next_pending;
        next_pending.reserve(pending.size());
        for (const auto& c : pending) {
            if (c.src == floor) {
                if (static_cast<int>(active_onboard.size()) + 1 <= elev.capacity_passengers &&
                    cur_weight + c.weight_kg <= elev.max_weight_kg + 1e-3f) {
                    float wait = std::max(0.0f, t - c.call_time);
                    total_cost += wait_weight_ * wait;
                    if (wait > aging_threshold_sec_) {
                        float excess = wait - aging_threshold_sec_;
                        total_cost += aging_weight_ * excess * excess;
                    }
                    if (c.is_new && new_call_wait_out != nullptr) {
                        *new_call_wait_out = wait;
                    }
                    active_onboard.push_back({c.target, c.weight_kg, c.call_time});
                    cur_weight += c.weight_kg;
                } else {
                    overload_events++;
                    next_pending.push_back(c);
                }
            } else {
                next_pending.push_back(c);
            }
        }
        pending.swap(next_pending);

        if (idx + 1 < route.size()) {
            t += elev.close_time;
        }
    }

    int unserved = static_cast<int>(active_onboard.size() + pending.size());
    if (unserved > 0 || overload_events > 0) {
        total_cost += 180.0f * static_cast<float>(unserved + overload_events);
    }
    total_cost += stop_penalty_ * static_cast<float>(stops_executed);
    return total_cost;
}

std::vector<std::vector<int>> SmartElevatorAllocator::generateCandidates(
    const ElevatorSnapshot& elev,
    int src,
    int target) const {
    const auto& base = elev.route_stops;
    const int n = static_cast<int>(base.size());
    std::vector<std::vector<int>> candidates;
    candidates.reserve(64);

    auto pushUnique = [&candidates](std::vector<int>&& cand) {
        if (std::find(candidates.begin(), candidates.end(), cand) == candidates.end()) {
            candidates.push_back(std::move(cand));
        }
    };

    int min_insert = 0;
    if (elev.is_moving && n > 0) {
        if ((elev.direction > 0 && src <= elev.current_floor + 0.15f) ||
            (elev.direction < 0 && src >= elev.current_floor - 0.15f)) {
            min_insert = 1;
        }
    }

    int max_n = std::min(n, 10);
    for (int i = min_insert; i <= max_n; ++i) {
        std::vector<int> with_src;
        int src_pos = i;
        if (i < n && base[i] == src) {
            with_src = base;
            src_pos = i;
        } else if (i > 0 && base[i - 1] == src) {
            with_src = base;
            src_pos = i - 1;
        } else {
            with_src = base;
            with_src.insert(with_src.begin() + i, src);
            src_pos = i;
        }

        int m = static_cast<int>(with_src.size());
        int max_j = std::min(m, src_pos + 10);
        for (int j = src_pos + 1; j <= max_j; ++j) {
            std::vector<int> cand;
            if (j < m && with_src[j] == target) {
                cand = with_src;
            } else if (j > 0 && with_src[j - 1] == target) {
                cand = with_src;
            } else {
                cand = with_src;
                cand.insert(cand.begin() + j, target);
            }
            pushUnique(std::move(cand));
        }
    }

    // Guaranteed tail-append fallback
    std::vector<int> tail = base;
    if (tail.empty() || tail.back() != src) tail.push_back(src);
    if (tail.back() != target) tail.push_back(target);
    pushUnique(std::move(tail));

    return candidates;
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
    int call_dir = (target > src) ? 1 : -1;

    for (const auto& p : elev.onboard) {
        if (p.target == target) exact_target = true;
        else if (std::abs(p.target - target) == 1) near_target = true;
    }
    for (const auto& c : elev.waiting) {
        if (c.target == target) exact_target = true;
        else if (std::abs(c.target - target) == 1) near_target = true;
        int c_dir = (c.target > c.src) ? 1 : -1;
        if (c.src == src && c_dir == call_dir) same_src_dir = true;
    }

    if (exact_target) adj -= grouping_bonus_;
    else if (near_target) adj -= near_grouping_bonus_;
    if (same_src_dir) adj -= near_grouping_bonus_;

    // Mild sectoring preference for lobby upward calls
    if (src == lobby_floor_ && target > lobby_floor_ && eligible_count >= 2) {
        int span = std::max(1, max_floor_ - lobby_floor_);
        float sector_w = static_cast<float>(span) / static_cast<float>(eligible_count);
        int ideal = std::min(eligible_count - 1,
                             static_cast<int>((target - lobby_floor_ - 1) / std::max(sector_w, 0.1f)));
        adj += std::abs(rank_idx - ideal) * 1.1f;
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

    // Input safety guards: reject degenerate or negative-time calls immediately
    if (src == target || current_time < 0.0f || weight_kg <= 0.0f) {
        return best;
    }

    std::vector<const ElevatorSnapshot*> eligible;
    for (const auto& e : elevators_) {
        if (src >= e.min_floor && src <= e.max_floor &&
            target >= e.min_floor && target <= e.max_floor &&
            weight_kg <= e.max_weight_kg + 1e-3f) {
            eligible.push_back(&e);
        }
    }
    if (eligible.empty()) {
        return best;
    }

    CallInfo new_call{src, target, current_time, weight_kg};
    const int n_elig = static_cast<int>(eligible.size());

    for (int rank = 0; rank < n_elig; ++rank) {
        const auto& elev = *eligible[rank];
        float base_cost = simulateRouteCost(elev, elev.route_stops, elev.onboard,
                                            elev.waiting, current_time);

        std::vector<CallInfo> combined_waiting = elev.waiting;
        combined_waiting.push_back(new_call);

        auto candidates = generateCandidates(elev, src, target);
        float elev_best_marginal = std::numeric_limits<float>::infinity();
        float elev_best_wait = 0.0f;
        std::vector<int> elev_best_route;

        for (const auto& cand : candidates) {
            float cand_wait = 0.0f;
            float new_cost = simulateRouteCost(elev, cand, elev.onboard,
                                               combined_waiting, current_time, &cand_wait);
            float marginal = new_cost - base_cost;
            if (marginal < elev_best_marginal) {
                elev_best_marginal = marginal;
                elev_best_wait = cand_wait;
                elev_best_route = cand;
            }
        }

        float total_score = elev_best_marginal + groupingAdjustment(elev, src, target, n_elig, rank);
        if (total_score < best.marginal_cost) {
            best.elevator_id = elev.id;
            best.estimated_wait = elev_best_wait;
            best.marginal_cost = total_score;
            best.planned_route = std::move(elev_best_route);
        }
    }

    return best;
}

}  // namespace smart_elevator
