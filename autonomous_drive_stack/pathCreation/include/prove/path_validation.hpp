#pragma once

#include "prove/planner.hpp"

#include <optional>

namespace prove::planning {

// Validates the current planner's piecewise-constant-curvature arc format.
// This does not check the environment, timestamp, current vehicle steering,
// actuator speed, speed profile, or whether the vehicle can track the path.
struct PathValidationConfig {
    double min_turn_radius = 5.09;
    double wheelbase = 2.78;
    double max_steering = 0.5;
    double position_tolerance_m = 1e-5;
    double angle_tolerance_rad = 1e-5;
    double curvature_tolerance = 1e-9;
    // Current primitives have constant curvature and change instantaneously at
    // joins. Default to rejecting any curvature jump, including the first arc.
    bool require_curvature_continuity = true;
    // Diagnostic limit on sampled |delta curvature| / delta arc length. Even if
    // it passes, a piecewise-constant join is still an instantaneous jump.
    std::optional<double> max_sampled_curvature_change_per_m;
};

struct PathValidationResult {
    bool valid = false;
    std::size_t index = 0;
    std::string reason;
    double max_sampled_curvature_change_per_m = 0.0;
};

PathValidationResult validateArcPath(const std::vector<PathPoint>& path,
                                     const PathValidationConfig& config = {});

} // namespace prove::planning
