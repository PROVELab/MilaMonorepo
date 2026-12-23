#include "prove/detections.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace prove::planning {
namespace {

bool finite(Vector3 v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}
bool validTime(DetectionTime t) { return t.nanosec < 1000000000U; }
long double seconds(DetectionTime t) {
    return static_cast<long double>(t.sec) + static_cast<long double>(t.nanosec) / 1000000000.0L;
}
bool validDuration(double duration) { return std::isfinite(duration) && duration >= 0; }
bool fresh(DetectionTime stamp, const DetectionTiming& timing) {
    if (!validTime(stamp)) return false;
    const auto age = seconds(timing.now) - seconds(stamp);
    return age <= timing.max_age_seconds && age >= -timing.max_future_seconds;
}
long double cross(Point2 o, Point2 a, Point2 b) {
    return (static_cast<long double>(a.x) - o.x) * (static_cast<long double>(b.y) - o.y) -
           (static_cast<long double>(a.y) - o.y) * (static_cast<long double>(b.x) - o.x);
}

// Use all eight box corners, not only yaw: a box with roll or pitch can
// occupy a larger region when projected onto the ground plane.
bool projectedBox(const DetectionBox3D& box, Polygon& polygon) {
    if (!finite(box.center) || !finite(box.size) ||
        box.size.x <= 0 || box.size.y <= 0 || box.size.z <= 0) return false;
    const Quaternion q = box.orientation;
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) return false;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(norm) || norm < 1e-12) return false;
    const double x = q.x / norm, y = q.y / norm, z = q.z / norm, w = q.w / norm;
    const double r00 = 1 - 2 * (y*y + z*z), r01 = 2 * (x*y - z*w), r02 = 2 * (x*z + y*w);
    const double r10 = 2 * (x*y + z*w), r11 = 1 - 2 * (x*x + z*z), r12 = 2 * (y*z - x*w);
    std::vector<Point2> points;
    points.reserve(8);
    for (int sx : {-1, 1}) for (int sy : {-1, 1}) for (int sz : {-1, 1}) {
        const double lx = sx * box.size.x / 2, ly = sy * box.size.y / 2, lz = sz * box.size.z / 2;
        const Point2 p{box.center.x + r00*lx + r01*ly + r02*lz,
                       box.center.y + r10*lx + r11*ly + r12*lz};
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
        points.push_back(p);
    }
    std::sort(points.begin(), points.end(), [](Point2 a, Point2 b) {
        return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
    points.erase(std::unique(points.begin(), points.end(), [](Point2 a, Point2 b) {
        return a.x == b.x && a.y == b.y;
    }), points.end());
    if (points.size() < 3) return false;
    Polygon hull;
    for (Point2 p : points) {
        while (hull.size() >= 2 && cross(hull[hull.size()-2], hull.back(), p) <= 0) hull.pop_back();
        hull.push_back(p);
    }
    const auto lower = hull.size();
    for (std::size_t i = points.size() - 1; i-- > 0;) {
        const Point2 p = points[i];
        while (hull.size() > lower && cross(hull[hull.size()-2], hull.back(), p) <= 0) hull.pop_back();
        hull.push_back(p);
    }
    hull.pop_back(); // The first point was repeated by the upper chain.
    if (hull.size() < 3 || cross(hull[0], hull[1], hull[2]) == 0) return false;
    hull.push_back(hull.front());
    polygon = std::move(hull);
    return true;
}
} // namespace

GridBuildResult overlayDetections3D(const OccupancyGrid& base,
                                    const DetectionHeader& snapshot,
                                    const DetectionBatch& batch,
                                    const DetectionTiming& timing) {
    GridBuildResult failure;
    if (snapshot.frame_id.empty() || !validTime(timing.now) ||
        !validDuration(timing.max_age_seconds) || !validDuration(timing.max_future_seconds) ||
        !validDuration(timing.max_snapshot_skew_seconds)) {
        failure.reason = "invalid planning frame, clock, or timing limits"; return failure;
    }
    if (batch.header.frame_id != snapshot.frame_id) {
        failure.reason = "detection array frame does not match planning frame"; return failure;
    }
    if (!fresh(snapshot.stamp, timing) || !fresh(batch.header.stamp, timing) ||
        std::abs(seconds(snapshot.stamp) - seconds(batch.header.stamp)) > timing.max_snapshot_skew_seconds) {
        failure.reason = "stale or unsynchronized detection array or planning snapshot"; return failure;
    }
    std::vector<Polygon> obstacles;
    obstacles.reserve(batch.detections.size());
    for (std::size_t i = 0; i < batch.detections.size(); ++i) {
        const auto& detection = batch.detections[i];
        if (detection.header.frame_id != snapshot.frame_id ||
            !fresh(detection.header.stamp, timing) ||
            std::abs(seconds(snapshot.stamp) - seconds(detection.header.stamp)) > timing.max_snapshot_skew_seconds) {
            failure.reason = "detection " + std::to_string(i) + " has a mismatched frame or timestamp";
            return failure;
        }
        Polygon polygon;
        if (!projectedBox(detection, polygon)) {
            failure.reason = "detection " + std::to_string(i) + " has an invalid 3D bounding box";
            return failure;
        }
        obstacles.push_back(std::move(polygon));
    }
    // No filtering by class or confidence: every valid detection is occupied.
    return overlayOccupiedPolygons(base, obstacles);
}
} // namespace prove::planning
