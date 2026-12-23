#include "prove/path_validation.hpp"

#include <algorithm>
#include <cmath>

namespace prove::planning {
namespace {
constexpr double pi = 3.14159265358979323846;
bool finitePoint(const PathPoint& p) {
    return std::isfinite(p.pose.x) && std::isfinite(p.pose.y) && std::isfinite(p.pose.yaw) &&
           std::isfinite(p.steering) && std::isfinite(p.curvature) && std::isfinite(p.arc_length);
}
bool positiveFinite(double x) { return std::isfinite(x) && x > 0.0; }
}

PathValidationResult validateArcPath(const std::vector<PathPoint>& path,
                                     const PathValidationConfig& cfg) {
    PathValidationResult out;
    const auto fail = [&](std::size_t i, const char* reason) {
        out.index = i;
        out.reason = reason;
        return out;
    };
    if (!positiveFinite(cfg.min_turn_radius) || !positiveFinite(cfg.wheelbase) ||
        !positiveFinite(cfg.max_steering) || cfg.max_steering >= pi / 2 ||
        !positiveFinite(cfg.position_tolerance_m) || !positiveFinite(cfg.angle_tolerance_rad) ||
        !std::isfinite(cfg.curvature_tolerance) || cfg.curvature_tolerance < 0 ||
        (cfg.max_sampled_curvature_change_per_m &&
         (!std::isfinite(*cfg.max_sampled_curvature_change_per_m) || *cfg.max_sampled_curvature_change_per_m < 0)))
        return fail(0, "invalid path validation configuration");
    if (path.empty()) return fail(0, "path is empty");
    if (!finitePoint(path[0]) || std::abs(path[0].arc_length) > cfg.position_tolerance_m)
        return fail(0, "invalid first point or nonzero initial arc length");
    const double max_curvature = 1.0 / cfg.min_turn_radius;
    if (!std::isfinite(max_curvature)) return fail(0, "invalid minimum turning radius");
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& point = path[i];
        if (!finitePoint(point)) return fail(i, "non-finite path point");
        if (std::abs(point.steering) > cfg.max_steering + cfg.angle_tolerance_rad ||
            std::abs(point.curvature) > max_curvature + cfg.curvature_tolerance)
            return fail(i, "steering or minimum turning radius exceeded");
        if (std::abs(std::tan(point.steering) / cfg.wheelbase - point.curvature) > cfg.curvature_tolerance)
            return fail(i, "steering and curvature disagree");
        if (i == 0) continue;
        const auto& previous = path[i - 1];
        const double ds = point.arc_length - previous.arc_length;
        if (!std::isfinite(ds) || ds <= 0) return fail(i, "arc length must increase");
        const double delta = std::abs(point.curvature - previous.curvature);
        const double sampled_rate = delta / ds;
        if (!std::isfinite(sampled_rate)) return fail(i, "invalid sampled curvature change");
        out.max_sampled_curvature_change_per_m = std::max(out.max_sampled_curvature_change_per_m, sampled_rate);
        if (cfg.require_curvature_continuity && delta > cfg.curvature_tolerance)
            return fail(i, "piecewise-constant curvature changes discontinuously at an arc join");
        if (cfg.max_sampled_curvature_change_per_m && sampled_rate > *cfg.max_sampled_curvature_change_per_m)
            return fail(i, "sampled curvature change exceeds configured limit");
        const double expected_yaw = previous.pose.yaw + point.curvature * ds;
        if (!std::isfinite(expected_yaw) ||
            std::abs(std::remainder(point.pose.yaw - expected_yaw, 2 * pi)) > cfg.angle_tolerance_rad)
            return fail(i, "heading does not match incoming arc and distance");
        double x, y;
        if (std::abs(point.curvature) < 1e-12) {
            x = previous.pose.x + ds * std::cos(previous.pose.yaw);
            y = previous.pose.y + ds * std::sin(previous.pose.yaw);
        } else {
            x = previous.pose.x + (std::sin(expected_yaw) - std::sin(previous.pose.yaw)) / point.curvature;
            y = previous.pose.y - (std::cos(expected_yaw) - std::cos(previous.pose.yaw)) / point.curvature;
        }
        if (!std::isfinite(x) || !std::isfinite(y) ||
            std::hypot(point.pose.x - x, point.pose.y - y) > cfg.position_tolerance_m)
            return fail(i, "position does not match incoming arc and distance");
    }
    out.valid = true;
    return out;
}
} // namespace prove::planning
