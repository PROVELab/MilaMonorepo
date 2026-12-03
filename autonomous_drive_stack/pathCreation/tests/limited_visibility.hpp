#pragma once

#include "visualizer_scenarios.hpp"

#include <algorithm>

namespace prove::planning::scenarios {

inline constexpr double visibility_radius = 20.0;
inline constexpr double planning_horizon = 10.0;
inline constexpr double distance_per_update = 1.5;

inline OccupancyGrid observedGrid(const OccupancyGrid& world, Pose current) {
    auto observed = world;
    const double half_cell = observed.resolution / 2;
    for (std::size_t row = 0; row < observed.height; ++row) {
        for (std::size_t col = 0; col < observed.width; ++col) {
            const double x = observed.origin_x + (col + 0.5) * observed.resolution;
            const double y = observed.origin_y + (row + 0.5) * observed.resolution;
            // A cell is visible only if its farthest corner is in range.
            if (std::hypot(std::abs(x - current.x) + half_cell,
                           std::abs(y - current.y) + half_cell) > visibility_radius) {
                observed.cells[row * observed.width + col] = -1;
            }
        }
    }
    return observed;
}

struct VisibilityFrame {
    Pose current;
    OccupancyGrid observed;
    DestinationResult result;
};

inline std::vector<VisibilityFrame> limitedVisibilityRun(const Scene& scene) {
    std::vector<VisibilityFrame> frames;
    Pose current = scene.start;
    for (int update = 0; update <= 120; ++update) {
        frames.push_back({current, observedGrid(scene.grid, current), {}});
        auto& frame = frames.back();
        if (!scene.planning) break;
        frame.result = planToDestination(frame.observed, current, scene.goal, planning_horizon, scene.config);
        if (frame.result.status != DestinationStatus::path_ready) break;
        const auto& path = frame.result.path.path;
        if (path.size() < 2) break;
        // Simulate perfect tracking of the first 1.5 m before observing again.
        const auto next = std::lower_bound(path.begin(), path.end(), distance_per_update - 1e-9,
                                           [](const PathPoint& point, double distance) {
                                               return point.arc_length < distance;
                                           });
        current = (next == path.end() ? path.back() : *next).pose;
    }
    return frames;
}

} // namespace prove::planning::scenarios
