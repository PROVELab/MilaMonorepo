#pragma once

#include "prove/planner.hpp"

namespace prove::planning {

// Both paths and the current rear-axle pose must already be expressed in the
// same, time-aligned metric frame. This only measures change; it neither checks
// collision safety nor selects or modifies a path.
struct StabilityConfig {
    double horizon_m = 5.0;
    double sample_spacing_m = 0.25;
    double max_projection_distance_m = 2.0;
};

struct StabilityResult {
    bool success = false;
    std::string reason;
    std::size_t sample_count = 0;
    double compared_length_m = 0.0;
    double max_position_difference_m = 0.0;
    double mean_position_difference_m = 0.0;
    double max_lateral_difference_m = 0.0;
    double mean_lateral_difference_m = 0.0;
    double max_heading_difference_rad = 0.0;
    double mean_heading_difference_rad = 0.0;
};

// Project the pose onto each path, then compare points at equal arc distances
// ahead, up to the requested horizon or the shorter remaining path. Distances
// are absolute; lateral is measured perpendicular to the old path's heading.
// Equally near branches at an exact crossing are rejected. Nearest-point
// projection can still choose the wrong branch near crossings: callers must
// ensure both paths describe the same branch and check compared_length_m.
StabilityResult measurePathStability(const std::vector<PathPoint>& previous,
                                     const std::vector<PathPoint>& next,
                                     Pose current, const StabilityConfig& config = {});

} // namespace prove::planning
