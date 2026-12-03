#include "prove/path_stability.hpp"
#include "path_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace prove::planning::path_geometry {
constexpr double two_pi = 6.28318530717958647692;

bool validPath(const std::vector<PathPoint>& path) {
    if (path.size() < 2) return false;
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& p = path[i];
        if (!std::isfinite(p.pose.x) || !std::isfinite(p.pose.y) || !std::isfinite(p.pose.yaw) ||
            !std::isfinite(p.arc_length) || p.arc_length < 0) return false;
        if (i) {
            const double distance = std::hypot(p.pose.x - path[i-1].pose.x, p.pose.y - path[i-1].pose.y);
            const double ds = p.arc_length - path[i-1].arc_length;
            if (!std::isfinite(distance) || !std::isfinite(ds) || distance < 1e-9 ||
                ds <= 0 || ds + 1e-7 < distance) return false;
        }
    }
    return true;
}

Projection project(const std::vector<PathPoint>& path, Pose pose) {
    Projection best{0, std::numeric_limits<double>::infinity(), false};
    for (std::size_t i = 1; i < path.size(); ++i) {
        const auto& a = path[i-1]; const auto& b = path[i];
        const double dx = b.pose.x - a.pose.x, dy = b.pose.y - a.pose.y;
        const double denom = dx*dx + dy*dy;
        const double t = std::clamp(((pose.x-a.pose.x)*dx + (pose.y-a.pose.y)*dy) / denom, 0.0, 1.0);
        const double distance = std::hypot(pose.x-(a.pose.x+t*dx), pose.y-(a.pose.y+t*dy));
        const double s = a.arc_length + t*(b.arc_length-a.arc_length);
        if (distance + 1e-9 < best.distance) best = {s, distance, false};
        else if (std::abs(distance - best.distance) <= 1e-9 && std::abs(s - best.s) > 1e-6)
            best.ambiguous = true;
    }
    return best;
}
Pose interpolate(const std::vector<PathPoint>& path, double s) {
    auto it = std::lower_bound(path.begin(), path.end(), s,
        [](const PathPoint& p, double value) { return p.arc_length < value; });
    if (it == path.begin()) return it->pose;
    if (it == path.end()) return path.back().pose;
    const auto& b = *it; const auto& a = *(it-1);
    const double t = (s-a.arc_length)/(b.arc_length-a.arc_length);
    return {a.pose.x+t*(b.pose.x-a.pose.x), a.pose.y+t*(b.pose.y-a.pose.y),
            std::remainder(a.pose.yaw+t*std::remainder(b.pose.yaw-a.pose.yaw,two_pi),two_pi)};
}
} // namespace prove::planning::path_geometry

namespace prove::planning {

StabilityResult measurePathStability(const std::vector<PathPoint>& previous,
                                     const std::vector<PathPoint>& next,
                                     Pose current, const StabilityConfig& config) {
    using namespace path_geometry;
    StabilityResult result;
    if (!validPath(previous) || !validPath(next) || !std::isfinite(current.x) ||
        !std::isfinite(current.y) || !std::isfinite(current.yaw) ||
        !std::isfinite(config.horizon_m) || config.horizon_m <= 0 ||
        !std::isfinite(config.sample_spacing_m) || config.sample_spacing_m <= 0 ||
        !std::isfinite(config.max_projection_distance_m) || config.max_projection_distance_m < 0) {
        result.reason = "invalid path, pose, or stability configuration"; return result;
    }
    const auto a = project(previous, current), b = project(next, current);
    if (!std::isfinite(a.distance) || !std::isfinite(b.distance) ||
        a.distance > config.max_projection_distance_m || b.distance > config.max_projection_distance_m) {
        result.reason = "current pose is too far from a path"; return result;
    }
    if (a.ambiguous || b.ambiguous) {
        result.reason = "ambiguous path projection"; return result;
    }
    const double length = std::min({config.horizon_m, previous.back().arc_length-a.s,
                                    next.back().arc_length-b.s});
    if (!std::isfinite(length) || length <= 1e-9 || length / config.sample_spacing_m > 100000) {
        result.reason = "insufficient common path ahead or excessive sampling"; return result;
    }
    const int intervals = std::max(1, static_cast<int>(std::ceil(length / config.sample_spacing_m)));
    for (int i = 0; i <= intervals; ++i) {
        const double offset = length * i / intervals;
        const Pose old = interpolate(previous, a.s + offset), fresh = interpolate(next, b.s + offset);
        const double dx = fresh.x-old.x, dy = fresh.y-old.y;
        const double position = std::hypot(dx, dy);
        const double lateral = std::abs(-std::sin(old.yaw)*dx + std::cos(old.yaw)*dy);
        const double heading = std::abs(std::remainder(fresh.yaw-old.yaw,two_pi));
        if (!std::isfinite(position) || !std::isfinite(lateral) || !std::isfinite(heading)) {
            result.reason = "non-finite comparison"; return result;
        }
        result.max_position_difference_m = std::max(result.max_position_difference_m, position);
        result.max_lateral_difference_m = std::max(result.max_lateral_difference_m, lateral);
        result.max_heading_difference_rad = std::max(result.max_heading_difference_rad, heading);
        result.mean_position_difference_m += position;
        result.mean_lateral_difference_m += lateral;
        result.mean_heading_difference_rad += heading;
    }
    result.sample_count = static_cast<std::size_t>(intervals + 1);
    result.compared_length_m = length;
    result.mean_position_difference_m /= result.sample_count;
    result.mean_lateral_difference_m /= result.sample_count;
    result.mean_heading_difference_rad /= result.sample_count;
    if (!std::isfinite(result.mean_position_difference_m) || !std::isfinite(result.mean_lateral_difference_m) ||
        !std::isfinite(result.mean_heading_difference_rad)) {
        result.reason = "non-finite comparison"; return result;
    }
    result.success = true;
    return result;
}
} // namespace prove::planning
