#include "prove/planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>

using namespace prove::planning;

void check(bool value, const std::string& message) {
    if (!value) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}

int main() {
    OccupancyGrid grid;
    grid.width = 80; grid.height = 40; grid.resolution = 0.5;
    grid.origin_x = -5; grid.origin_y = -10;
    grid.cells.assign(grid.width * grid.height, 0);
    Config config;
    config.smooth_path = false;
    const Pose destination{24, 0, 0};
    Pose current{0, 0, 0};
    double previous_x = current.x;
    int updates = 0;

    // The final goal stays fixed. Simulate localization moving to each returned
    // endpoint, including the final tolerance, before declaring arrival.
    while (updates++ < 8) {
        const auto result = planToDestination(grid, current, destination, 8.0, config);
        check(result.path.success, "planning failed: " + result.path.reason);
        if (result.status == DestinationStatus::destination_reached) {
            check(std::hypot(current.x - destination.x, current.y - destination.y) <= config.goal_tolerance,
                  "arrival requires the current pose to reach the final goal");
            check(result.path.path.size() == 1, "arrival should contain only the current pose");
            break;
        }
        check(result.status == DestinationStatus::path_ready && result.path.path.size() > 1,
              "an unreached final goal must produce a local path");
        double path_length = 0;
        for (std::size_t i = 1; i < result.path.path.size(); ++i) {
            const auto& a = result.path.path[i - 1].pose;
            const auto& b = result.path.path[i].pose;
            path_length += std::hypot(b.x - a.x, b.y - a.y);
        }
        check(path_length <= 8.0 + config.primitive_length + 1e-6,
              "local path must respect the horizon plus one primitive");
        const Pose endpoint = result.path.path.back().pose;
        check(endpoint.x > previous_x, "each simulated local plan should make progress");
        previous_x = endpoint.x;
        current = endpoint;
    }
    check(updates <= 8, "successive updates should eventually reach the final destination");

    const auto beyond_map = planToDestination(grid, {0, 0, 0}, {100, 0, 0}, 8.0, config);
    check(beyond_map.status == DestinationStatus::path_ready && beyond_map.path.success,
          "the fixed destination may lie beyond the local map");
    check(beyond_map.path.path.back().pose.x < grid.origin_x + grid.width * grid.resolution,
          "local path must stay within the observed map");

    auto obstacle = grid;
    for (std::size_t y = 0; y < obstacle.height; ++y) {
        for (std::size_t x = 0; x < obstacle.width; ++x) {
            const double cx = obstacle.origin_x + (x + 0.5) * obstacle.resolution;
            const double cy = obstacle.origin_y + (y + 0.5) * obstacle.resolution;
            if (cx >= 7.0 && cx < 8.0 && std::abs(cy) < 0.5)
                obstacle.cells[y * obstacle.width + x] = 100;
        }
    }
    const auto detour = planToDestination(obstacle, {0, 0, 0}, destination, 10.0, config);
    check(detour.status == DestinationStatus::path_ready && detour.path.success,
          "updated map should produce a local detour around the obstacle");
    bool moved_aside = false;
    for (const auto& point : detour.path.path) moved_aside |= std::abs(point.pose.y) > 1.0;
    check(moved_aside, "the local path should move aside for the new obstacle");

    // Failure never reuses a previous local path.
    auto blocked = grid;
    std::fill(blocked.cells.begin(), blocked.cells.end(), -1);
    const auto failure = planToDestination(blocked, {0, 0, 0}, destination, 8.0, config);
    check(failure.status == DestinationStatus::no_path && failure.path.path.empty() &&
          !failure.path.reason.empty(), "blocked map should return no usable path");
    const auto invalid = planToDestination(grid, {0, 0, 0}, destination,
                                           std::numeric_limits<double>::quiet_NaN(), config);
    check(invalid.status == DestinationStatus::no_path && invalid.path.path.empty(),
          "invalid horizon must fail closed");
    std::cout << "Destination replanning tests passed\n";
}
