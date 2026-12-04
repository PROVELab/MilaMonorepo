#pragma once

#include "prove/planner.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

namespace prove::planning {

// Ordered, absolute destination waypoints.  The caller owns frame and time
// validation; this transport-independent state machine only decides which
// waypoint is currently active.
class WaypointGoalState {
public:
    WaypointGoalState(std::vector<Pose> waypoints, double arrival_radius_m)
        : waypoints_(std::move(waypoints)), arrival_radius_m_(arrival_radius_m) {
        if (!std::isfinite(arrival_radius_m_) || arrival_radius_m_ <= 0.0) {
            throw std::invalid_argument("waypoint arrival radius must be finite and positive");
        }
        for (const auto& waypoint : waypoints_) {
            if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y) ||
                !std::isfinite(waypoint.yaw)) {
                throw std::invalid_argument("waypoints must contain finite x, y, and yaw values");
            }
        }
    }

    const Pose* active() const {
        return next_ < waypoints_.size() ? &waypoints_[next_] : nullptr;
    }

    std::size_t next_index() const { return next_; }
    std::size_t size() const { return waypoints_.size(); }
    bool complete() const { return next_ == waypoints_.size(); }

    // Advances through every reached waypoint.  The loop deliberately handles
    // nearby waypoints correctly when a localization update lands within more
    // than one acceptance circle.
    bool update(double x, double y) {
        if (!std::isfinite(x) || !std::isfinite(y)) return false;
        const double radius_squared = arrival_radius_m_ * arrival_radius_m_;
        bool advanced = false;
        while (const Pose* waypoint = active()) {
            const double dx = x - waypoint->x;
            const double dy = y - waypoint->y;
            if (dx * dx + dy * dy > radius_squared) break;
            ++next_;
            advanced = true;
        }
        return advanced;
    }

private:
    std::vector<Pose> waypoints_;
    double arrival_radius_m_;
    std::size_t next_ = 0;
};

}  // namespace prove::planning
