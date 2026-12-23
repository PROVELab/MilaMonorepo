#include "prove/path_validation.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace prove::planning;
namespace {
void check(bool condition, const char* message) {
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
PathPoint advance(const PathPoint& previous, double curvature, double length) {
    PathPoint point;
    point.curvature = curvature;
    point.steering = std::atan(2.78 * curvature);
    point.arc_length = previous.arc_length + length;
    point.pose.yaw = previous.pose.yaw + curvature * length;
    if (curvature == 0) {
        point.pose.x = previous.pose.x + length * std::cos(previous.pose.yaw);
        point.pose.y = previous.pose.y + length * std::sin(previous.pose.yaw);
    } else {
        point.pose.x = previous.pose.x + (std::sin(point.pose.yaw) - std::sin(previous.pose.yaw)) / curvature;
        point.pose.y = previous.pose.y - (std::cos(point.pose.yaw) - std::cos(previous.pose.yaw)) / curvature;
    }
    return point;
}
}
int main() {
    const PathPoint start{{0, 0, 0}, 0, 0, 0};
    const auto straight_end = advance(start, 0, 1);
    const auto turning_end = advance(straight_end, 0.1, 1);
    check(validateArcPath({start, straight_end}).valid, "a straight path should validate");
    const auto discontinuous = validateArcPath({start, straight_end, turning_end});
    check(!discontinuous.valid && discontinuous.index == 2, "a curvature jump must be rejected");
    PathValidationConfig permissive;
    permissive.require_curvature_continuity = false;
    check(validateArcPath({start, straight_end, turning_end}, permissive).valid,
          "opted-out geometry validation may inspect discontinuous arcs");
    permissive.max_sampled_curvature_change_per_m = 0.2;
    check(validateArcPath({start, straight_end, turning_end}, permissive).valid,
          "sampled change limit is a separate diagnostic");
    permissive.require_curvature_continuity = true;
    check(!validateArcPath({start, straight_end, turning_end}, permissive).valid,
          "a passing sampled rate must never prove continuity");
    permissive.require_curvature_continuity = false;
    permissive.max_sampled_curvature_change_per_m = 0.05;
    check(!validateArcPath({start, straight_end, turning_end}, permissive).valid,
          "sampled rate limit must be applied when configured");
    auto bad = straight_end; bad.arc_length = 0;
    check(!validateArcPath({start, bad}).valid, "repeated arc length must fail");
    bad = straight_end; bad.pose.y = 1;
    check(!validateArcPath({start, bad}).valid, "impossible motion geometry must fail");
    bad = straight_end; bad.pose.x = std::numeric_limits<double>::quiet_NaN();
    check(!validateArcPath({start, bad}).valid, "nonfinite points must fail");
    auto too_tight = start;
    too_tight.curvature = 0.2; too_tight.steering = std::atan(2.78 * 0.2);
    PathValidationConfig radius_test; radius_test.max_steering = 0.6;
    check(!validateArcPath({too_tight}, radius_test).valid, "less than 5.09 m radius must fail");
    check(!validateArcPath({}).valid, "empty path must fail");

    OccupancyGrid grid;
    grid.width = 70; grid.height = 40; grid.resolution = 0.5;
    grid.origin_x = -5; grid.origin_y = -10; grid.cells.assign(grid.width * grid.height, 0);
    Config planner_config;
    auto straight = plan(grid, {0,0,0}, {20,0,0}, planner_config);
    check(straight.success && validateArcPath(straight.path).valid,
          "planner straight output should pass validation");
    for (std::size_t row = 0; row < grid.height; ++row) {
        for (std::size_t col = 0; col < grid.width; ++col) {
            const double x = grid.origin_x + (col + 0.5) * grid.resolution;
            const double y = grid.origin_y + (row + 0.5) * grid.resolution;
            if (x >= 9 && x < 10 && std::abs(y) < 0.5) grid.cells[row * grid.width + col] = 100;
        }
    }
    auto detour = plan(grid, {0,0,0}, {20,0,0}, planner_config);
    check(detour.success, "detour should be found");
    const auto checked = validateArcPath(detour.path);
    check(!checked.valid && checked.reason.find("discontinuously") != std::string::npos,
          "current curved planner output must not be reported continuous");
    PathValidationConfig geometry_only; geometry_only.require_curvature_continuity = false;
    const auto geometry = validateArcPath(detour.path, geometry_only);
    check(geometry.valid, "current planner geometry should validate when continuity is explicitly disabled");
    std::cout << "Path validation tests passed\n";
}
