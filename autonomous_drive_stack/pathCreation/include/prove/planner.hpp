#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace prove::planning {

// All distances are meters and all angles are radians. Pose is the rear axle.
struct Pose { double x = 0.0, y = 0.0, yaw = 0.0; };

// Axis-aligned, row-major grid in the same frame as the poses. The origin is
// the lower-left corner of cell (0,0). Negative values are unknown and blocked.
struct OccupancyGrid {
    std::size_t width = 0, height = 0;
    double resolution = 0.0, origin_x = 0.0, origin_y = 0.0;
    std::vector<std::int8_t> cells;
};

struct Config {
    // Values reported for the Mila simulation asset; confirm against the
    // authoritative vehicle before use.
    double wheelbase = 2.78;
    double max_steering = 0.5;
    double min_turn_radius = 5.09;
    // 3.377184 m body length and 2.4384 m body width. Assume equal front
    // and rear overhangs with the default 2.78 m wheelbase.
    double front_extent = 3.078592, rear_extent = 0.298592, half_width = 1.2192;
    double safety_margin = 0.35;
    double primitive_length = 0.75;
    double goal_tolerance = 0.8, goal_yaw_tolerance = 0.35;
    double steering_penalty = 0.04, steering_change_penalty = 0.3;
    int heading_bins = 72, max_expansions = 100000, occupied_threshold = 50;
    bool require_goal_yaw = false;
    bool smooth_path = true;
    double vehicle_height = 2.063496; // Physical height for display. The grid is 2D.
    double previous_path_horizon_m = 5.0;
    double previous_path_weight = 0.0; // Cost per meter of RMS position error.
};

// Steering and curvature describe the incoming arc ending at this point.
// arc_length is cumulative distance from the start in meters.
struct PathPoint { Pose pose; double steering = 0.0, curvature = 0.0, arc_length = 0.0; };
struct Result {
    bool success = false;
    std::string reason;
    int expanded = 0;
    double cost = 0.0; // Hybrid A* search cost before smoothing.
    bool smoothing_applied = false;
    std::vector<PathPoint> path;
};

// Forward-only Hybrid A*. An unsuccessful result always has an empty path.
// previous_path is the last accepted path in the same time-aligned frame.
Result plan(const OccupancyGrid& grid, Pose start, Pose goal, const Config& config = {},
            const std::vector<PathPoint>& previous_path = {});

enum class DestinationStatus { path_ready, destination_reached, no_path };

struct DestinationResult {
    DestinationStatus status = DestinationStatus::no_path;
    // On path_ready, path.path.back() is the local endpoint. On
    // destination_reached, it contains the current pose only.
    Result path;
};

// Replan from the latest pose towards a fixed destination. horizon_m limits
// the local path by arc length (rounded up to a whole motion primitive), not
// the final trip length. The destination can lie outside the observed grid.
// Failure always returns no_path with an empty path.
DestinationResult planToDestination(const OccupancyGrid& grid, Pose start, Pose destination,
                                    double horizon_m = 10.0, const Config& config = {},
                                    const std::vector<PathPoint>& previous_path = {});

}  // namespace prove::planning
