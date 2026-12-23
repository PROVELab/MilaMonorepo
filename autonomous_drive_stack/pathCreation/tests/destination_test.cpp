#include "prove/planner.hpp"
#include "prove/path_stability.hpp"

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

    const Pose start{0, 0, 0};
    const auto open_path = planToDestination(grid, start, destination, 10.0, config);
    auto continuity = config;
    continuity.previous_path_weight = 4.0;
    const auto biased = planToDestination(grid, start, destination, 10.0, continuity, detour.path.path);
    const auto unweighted_difference = measurePathStability(detour.path.path, open_path.path.path, start);
    const auto weighted_difference = measurePathStability(detour.path.path, biased.path.path, start);
    check(unweighted_difference.success && weighted_difference.success &&
          weighted_difference.max_position_difference_m < unweighted_difference.max_position_difference_m,
          "the RMS penalty should favor the previous path in the near field");
    const auto changed_grid = planToDestination(obstacle, start, destination, 10.0, continuity, open_path.path.path);
    check(changed_grid.path.success && std::abs(changed_grid.path.path.back().pose.y) > 1.0,
          "a blocked previous path should still give way to a collision-free detour");

    // Force straight motion to isolate the RMS calculation. The reference
    // rises at 30 degrees, so the pointwise separation at distance s is k*s.
    const std::vector<PathPoint> tilted{{start, 0, 0, 0}, {{std::sqrt(3.0), 1, 0}, 0, 0, 2}};
    continuity.steering_penalty = 1000.0;
    const double k = std::hypot(1.0 - std::sqrt(3.0) / 2.0, 0.5);
    const auto short_path = planToDestination(grid, start, destination, 0.75, continuity, tilted);
    const double rms = k * std::sqrt((0.125 * 0.125 + 0.375 * 0.375 + 0.625 * 0.625) / 3);
    check(short_path.path.success &&
          std::abs(short_path.path.cost - (0.75 + continuity.previous_path_weight * rms)) < 1e-9,
          "a short terminal path should normalize the RMS by its actual overlap");
    continuity.previous_path_horizon_m = 0.5;
    const auto clipped = plan(grid, start, {1.5, 0, 0}, continuity, tilted);
    const double clipped_rms = k * std::sqrt((0.125 * 0.125 + 0.375 * 0.375) / 2);
    check(clipped.success && std::abs(clipped.cost - (0.75 + continuity.previous_path_weight * clipped_rms)) < 1e-9,
          "the RMS comparison should end at the configured distance within a primitive");
    continuity.previous_path_horizon_m = 0.0;
    const auto disabled = plan(grid, start, {1.5, 0, 0}, continuity, tilted);
    check(disabled.success && disabled.cost == 0.75, "zero comparison horizon should disable the penalty");

    // Failure never reuses a previous local path, even with the bias enabled.
    auto blocked = grid;
    std::fill(blocked.cells.begin(), blocked.cells.end(), -1);
    continuity.previous_path_horizon_m = 5.0;
    const auto failure = planToDestination(blocked, start, destination, 8.0, continuity, open_path.path.path);
    check(failure.status == DestinationStatus::no_path && failure.path.path.empty() &&
          !failure.path.reason.empty(), "blocked map should return no usable path");
    const auto invalid = planToDestination(grid, {0, 0, 0}, destination,
                                           std::numeric_limits<double>::quiet_NaN(), config);
    check(invalid.status == DestinationStatus::no_path && invalid.path.path.empty(),
          "invalid horizon must fail closed");
    std::cout << "Destination replanning tests passed\n";
}
