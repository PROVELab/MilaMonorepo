#include "prove/path_stability.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace prove::planning;
namespace {
void check(bool b, const char* message) {
    if (!b) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
std::vector<PathPoint> straight(double start, double end, double step, double lateral = 0) {
    std::vector<PathPoint> points;
    for (double x = start; x <= end + 1e-8; x += step)
        points.push_back({{x,lateral,0},0,0,x-start});
    return points;
}
}
int main() {
    const auto old = straight(0, 12, 1);
    const auto same = straight(0, 12, 0.5);
    const auto shifted = straight(0, 12, 0.5, 0.5);
    const Pose current{3,0,0};
    const StabilityConfig cfg{5,0.25,2};
    auto result = measurePathStability(old, same, current, cfg);
    check(result.success && result.compared_length_m == 5 && result.sample_count == 21,
          "identical path with different sampling should compare over the full horizon");
    check(result.max_position_difference_m < 1e-8 && result.max_heading_difference_rad < 1e-8,
          "equivalent paths should have no measured change");
    result = measurePathStability(old, shifted, current, cfg);
    check(result.success && std::abs(result.max_lateral_difference_m - 0.5) < 1e-8 &&
          std::abs(result.mean_position_difference_m - 0.5) < 1e-8,
          "lateral shift should be reflected in the distance statistics");
    result = measurePathStability(old, straight(2,12,0.5), current, cfg);
    check(result.success && result.max_position_difference_m < 1e-8,
          "projecting from a new start should align the same route");
    result = measurePathStability(old, straight(2,6,0.5), current, cfg);
    check(result.success && std::abs(result.compared_length_m-3) < 1e-8,
          "shorter path should expose the actual comparison length");
    auto heading = same;
    for (auto& p : heading) p.pose.yaw = 0.2;
    result = measurePathStability(old, heading, current, cfg);
    check(result.success && std::abs(result.max_heading_difference_rad-0.2) < 1e-8,
          "heading difference must be reported");
    auto invalid = old; invalid[1].arc_length = 0;
    check(!measurePathStability(invalid, same, current, cfg).success, "nonmonotonic length must fail");
    invalid = old; invalid[1].pose.x = std::numeric_limits<double>::quiet_NaN();
    check(!measurePathStability(invalid, same, current, cfg).success, "non-finite pose must fail");
    check(!measurePathStability(old, same, {3,3,0}, cfg).success, "pose too far from paths must fail");
    check(!measurePathStability(old, same, {12,0,0}, cfg).success, "no common path ahead must fail");
    check(!measurePathStability(old, same, current, {5,0,2}).success, "invalid sampling must fail");
    const double diagonal = std::sqrt(8.0);
    std::vector<PathPoint> crossing{{{-1,-1,0},0,0,0}, {{1,1,0},0,0,diagonal},
        {{-1,1,0},0,0,diagonal+2}, {{1,-1,0},0,0,2*diagonal+2}};
    check(!measurePathStability(crossing, crossing, {0,0,0}, cfg).success,
          "equidistant crossing branches must be rejected");
    std::cout << "Path stability tests passed\n";
}
