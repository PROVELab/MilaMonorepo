#include "sensorFusion/Association.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {
constexpr double kMapConePadM = 1.10;
constexpr double kImageEdgePaddingPx = 8.0;
constexpr double kMapGroundSlabHalfHeightM = 0.08;
// Interior boxes constrain both sides of the ground region. Allow a return
// from the lower cone or a slightly biased pose to support that region.
constexpr double kMapInteriorSeedHeightToleranceM = 0.12;

bool validPoint(const ProjectedPoint& p) {
    return std::isfinite(p.u) && std::isfinite(p.v) &&
        std::isfinite(p.camera_depth) && p.camera_depth > 0 &&
        std::isfinite(p.lidar_xyz.x) && std::isfinite(p.lidar_xyz.y) &&
        std::isfinite(p.lidar_xyz.z);
}

bool inBox(const ProjectedPoint& p, const Detection2D& box) {
    return p.u >= box.xmin && p.u <= box.xmax &&
        p.v >= box.ymin && p.v <= box.ymax;
}

std::vector<Eigen::Vector2d> footprintHull(std::vector<Eigen::Vector2d> points)
{
    std::sort(points.begin(), points.end(), [](const auto& a, const auto& b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
    points.erase(std::unique(points.begin(), points.end(), [](const auto& a, const auto& b) {
        return a.x() == b.x() && a.y() == b.y();
    }), points.end());
    if (points.size() < 3)
        return {};
    const auto cross = [](const Eigen::Vector2d& a, const Eigen::Vector2d& b,
                          const Eigen::Vector2d& c) {
        return (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
    };
    std::vector<Eigen::Vector2d> hull;
    const auto append = [&](const Eigen::Vector2d& p, std::size_t floor) {
        while (hull.size() >= floor + 2 && cross(hull[hull.size()-2], hull.back(), p) <= 0.0)
            hull.pop_back();
        hull.push_back(p);
    };
    for (const auto& p : points)
        append(p, 0);
    const auto lower_floor = hull.size() - 1;
    for (auto p = std::next(points.rbegin()); p != points.rend(); ++p)
        append(*p, lower_floor);
    hull.pop_back(); // The first vertex was repeated by the upper chain.
    return hull.size() >= 3 ? hull : std::vector<Eigen::Vector2d>{};
}
} // namespace

std::optional<AssociatedDetection> associateDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points,
    const AssociationOptions& options) {
    if (!std::isfinite(options.depth_tolerance) || options.depth_tolerance < 0 ||
        options.min_dimension_points < 3) {
        throw std::invalid_argument("association requires finite nonnegative depth tolerance and at least 3 dimension points");
    }
    if (!std::isfinite(detection.xmin) || !std::isfinite(detection.xmax) ||
        !std::isfinite(detection.ymin) || !std::isfinite(detection.ymax) ||
        detection.xmin >= detection.xmax || detection.ymin >= detection.ymax) {
        return std::nullopt;
    }
    const double cx = (double(detection.xmin) + detection.xmax) / 2.0;
    const double cy = (double(detection.ymin) + detection.ymax) / 2.0;
    double best = std::numeric_limits<double>::infinity();
    const ProjectedPoint* seed = nullptr;
    for (const auto& point : points) {
        if (!validPoint(point) || !inBox(point, detection)) continue;
        const double distance = std::hypot(point.u - cx, point.v - cy);
        if (distance < best) {
            best = distance;
            seed = &point;
        }
    }
    if (!seed) return std::nullopt;

    AssociatedDetection result{seed->lidar_xyz, std::nullopt, 0};
    Point3D low = seed->lidar_xyz, high = seed->lidar_xyz;
    for (const auto& point : points) {
        if (!validPoint(point) || !inBox(point, detection) ||
            std::abs(double(point.camera_depth) - seed->camera_depth) > options.depth_tolerance) {
            continue;
        }
        ++result.support_points;
        low.x = std::min(low.x, point.lidar_xyz.x);
        low.y = std::min(low.y, point.lidar_xyz.y);
        low.z = std::min(low.z, point.lidar_xyz.z);
        high.x = std::max(high.x, point.lidar_xyz.x);
        high.y = std::max(high.y, point.lidar_xyz.y);
        high.z = std::max(high.z, point.lidar_xyz.z);
    }
    if (result.support_points >= options.min_dimension_points) {
        const Eigen::Vector3d minimum(low.x, low.y, low.z);
        const Eigen::Vector3d maximum(high.x, high.y, high.z);
        const Eigen::Vector3d center = (minimum + maximum) / 2;
        const Eigen::Vector3d size = maximum - minimum;
        if ((size.array() <= std::numeric_limits<float>::max()).all()) {
            result.position = {float(center.x()), float(center.y()), float(center.z())};
            result.bounds = ObjectBounds{result.position,
                {float(size.x()), float(size.y()), float(size.z())}};
        }
    }
    return result;
}

std::optional<AssociatedDetection> associateMapConeDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points,
    const AssociationOptions& options) {
    auto result = associateDetection(detection, points, options);
    if (!result) return std::nullopt;
    const auto has_volume = [](const ObjectBounds& box) {
        return box.size.x > 0 && box.size.y > 0 && box.size.z > 0;
    };
    if (result->bounds && has_volume(*result->bounds)) return result;

    const double cx = (double(detection.xmin) + detection.xmax) / 2.0;
    const double cy = (double(detection.ymin) + detection.ymax) / 2.0;
    auto pixelDistance = [cx, cy](const ProjectedPoint* p) {
        return std::hypot(p->u - cx, p->v - cy);
    };
    std::vector<const ProjectedPoint*> candidates;
    for (const auto& point : points) {
        if (validPoint(point) && inBox(point, detection)) candidates.push_back(&point);
    }
    std::stable_sort(candidates.begin(), candidates.end(),
                     [&](const auto* a, const auto* b) { return pixelDistance(a) < pixelDistance(b); });

    auto vector = [](const ProjectedPoint* point) {
        const auto& p = point->lidar_xyz;
        return Eigen::Vector3d(p.x, p.y, p.z);
    };
    auto bounds = [](const Eigen::Vector3d& lo, const Eigen::Vector3d& hi) {
        const Eigen::Vector3d center = (lo + hi) / 2;
        const Eigen::Vector3d size = hi - lo;
        return ObjectBounds{{float(center.x()), float(center.y()), float(center.z())},
                            {float(size.x()), float(size.y()), float(size.z())}};
    };

    // The unpadded base and height are 0.38 m, 0.38 m, and 0.71 m. A 0.90 m
    // margin in each direction from a cone return covers that asset in any pose.
    constexpr double cone_diameter_m = 0.90;
    std::optional<ObjectBounds> sparse_bounds;
    for (const auto* seed : candidates) {
        std::size_t count = 0;
        Eigen::Vector3d lo = vector(seed);
        Eigen::Vector3d hi = lo;
        for (const auto* point : candidates) {
            if (std::abs(double(point->camera_depth) - seed->camera_depth) > options.depth_tolerance) {
                continue;
            }
            ++count;
            lo = lo.cwiseMin(vector(point));
            hi = hi.cwiseMax(vector(point));
        }
        const Eigen::Vector3d size = hi - lo;
        if (count >= options.min_dimension_points && (size.array() > 0).all() &&
            (size.array() <= std::numeric_limits<float>::max()).all()) {
            const auto measured = bounds(lo, hi);
            return AssociatedDetection{measured.center, measured, count};
        }

        // Use the original seed's corroborating pair only if no sized group
        // exists. A lone or duplicate return cannot establish occupied volume.
        const double separation = size.norm();
        if (seed == candidates.front() && count == 2 &&
            separation > 0 && separation <= cone_diameter_m) {
            const auto pad = Eigen::Vector3d::Constant(cone_diameter_m);
            const auto candidate = bounds(lo - pad, hi + pad);
            if (has_volume(candidate)) sparse_bounds = candidate;
        }
    }
    if (sparse_bounds) return AssociatedDetection{sparse_bounds->center, sparse_bounds, 2};
    return result;
}

MapConeFrustum boundMapConeFrustum(
    const Detection2D& detection, const CameraCalibration& camera,
    const RigidTransform& world_to_camera, const RigidTransform& world_to_lidar,
    const Eigen::Vector3d& map_min, const Eigen::Vector3d& map_max)
{
    if (!std::isfinite(detection.xmin) || !std::isfinite(detection.xmax) ||
        !std::isfinite(detection.ymin) || !std::isfinite(detection.ymax) ||
        detection.xmin >= detection.xmax || detection.ymin >= detection.ymax ||
        detection.xmin < 0 || detection.ymin < 0 ||
        detection.xmax > camera.width || detection.ymax > camera.height ||
        !std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
        !std::isfinite(camera.cx) || !std::isfinite(camera.cy) ||
        camera.fx <= 0 || camera.fy <= 0 ||
        !world_to_camera.rotation.allFinite() || !world_to_camera.translation.allFinite() ||
        !world_to_lidar.rotation.allFinite() || !world_to_lidar.translation.allFinite() ||
        !map_min.allFinite() || !map_max.allFinite() || (map_min.array() >= map_max.array()).any())
        return {};

    // An image-edge box may be truncated. Leave that image edge unconstrained.
    constexpr double pixel_pad = kImageEdgePaddingPx;
    constexpr double plane_pad_m = 0.20;
    const double left = (detection.xmin - pixel_pad - camera.cx) / camera.fx;
    const double right = (detection.xmax + pixel_pad - camera.cx) / camera.fx;
    const double top = (detection.ymin - pixel_pad - camera.cy) / camera.fy;
    const double bottom = (detection.ymax + pixel_pad - camera.cy) / camera.fy;
    const std::array<Eigen::Vector3d, 5> camera_normals{
        Eigen::Vector3d{-1, 0, left}, Eigen::Vector3d{1, 0, -right},
        Eigen::Vector3d{0, -1, top}, Eigen::Vector3d{0, 1, -bottom},
        Eigen::Vector3d{0, 0, -1}};
    const std::array<bool, 5> active{
        detection.xmin > pixel_pad, detection.xmax < camera.width - pixel_pad,
        detection.ymin > pixel_pad, detection.ymax < camera.height - pixel_pad, true};
    std::array<Eigen::Vector3d, 5> normals;
    std::array<double, 5> limits;
    for (std::size_t i = 0; i < normals.size(); ++i)
    {
        normals[i] = world_to_camera.rotation.transpose() * camera_normals[i];
        limits[i] = -camera_normals[i].dot(world_to_camera.translation) +
                    plane_pad_m * camera_normals[i].norm();
        if (!normals[i].allFinite() || !std::isfinite(limits[i]))
            return {};
    }

    Eigen::Vector3d lo = map_min;
    Eigen::Vector3d hi = map_max;
    // Each inequality can only remove coordinates that cannot satisfy it,
    // even with the most favorable values of the other coordinates.
    constexpr double tolerance = 1e-8;
    for (int pass = 0; pass < 8; ++pass)
    {
        for (std::size_t i = 0; i < normals.size(); ++i)
        {
            if (!active[i])
                continue;
            const auto& n = normals[i];
            const Eigen::Vector3d favorable = (n.array() >= 0).select(lo, hi);
            const double slack = limits[i] + tolerance - n.dot(favorable);
            if (slack < 0.0)
                return {std::nullopt, true, {}};
            for (Eigen::Index axis = 0; axis < 3; ++axis)
            {
                if (n[axis] > tolerance)
                    hi[axis] = std::min(hi[axis], favorable[axis] + slack / n[axis]);
                else if (n[axis] < -tolerance)
                    lo[axis] = std::max(lo[axis], favorable[axis] + slack / n[axis]);
            }
        }
    }

    const Eigen::Vector3d center = world_to_lidar.rotation * ((lo + hi) / 2.0) +
                                   world_to_lidar.translation;
    // Any observed part can be up to the cone's diameter from its opposite side.
    // Include the whole cone plus a margin for the estimated simulation pose.
    const Eigen::Vector3d half = world_to_lidar.rotation.cwiseAbs() * ((hi - lo) / 2.0) +
                                 Eigen::Vector3d::Constant(kMapConePadM);
    const auto limit = static_cast<double>(std::numeric_limits<float>::max());
    if (!center.allFinite() || !half.allFinite() || center.cwiseAbs().maxCoeff() > limit ||
        (2.0 * half).maxCoeff() > limit)
        return {};

    // A bounded convex polyhedron is the hull of its vertices. Enumerate
    // intersections of triples of planes, then project the feasible vertices
    // to world XY and pad for cone size and pose uncertainty.
    struct Plane { Eigen::Vector3d normal; double limit; };
    std::vector<Plane> planes;
    for (Eigen::Index axis = 0; axis < 3; ++axis)
    {
        const Eigen::Vector3d unit = Eigen::Vector3d::Unit(axis);
        planes.push_back({unit, map_max[axis]});
        planes.push_back({-unit, -map_min[axis]});
    }
    for (std::size_t i = 0; i < normals.size(); ++i)
        if (active[i])
            planes.push_back({normals[i], limits[i]});
    std::vector<Eigen::Vector2d> padded_vertices;
    for (std::size_t i = 0; i + 2 < planes.size(); ++i)
        for (std::size_t j = i + 1; j + 1 < planes.size(); ++j)
            for (std::size_t k = j + 1; k < planes.size(); ++k)
            {
                const auto& a = planes[i];
                const auto& b = planes[j];
                const auto& c = planes[k];
                const Eigen::Vector3d bc = b.normal.cross(c.normal);
                const double det = a.normal.dot(bc);
                if (std::abs(det) < 1e-12)
                    continue;
                const Eigen::Vector3d p = (a.limit * bc + b.limit * c.normal.cross(a.normal) +
                                           c.limit * a.normal.cross(b.normal)) / det;
                if (!p.allFinite() || std::any_of(planes.begin(), planes.end(), [&](const auto& plane) {
                        return plane.normal.dot(p) > plane.limit + 1e-7;
                    }))
                    continue;
                for (double dx : {-kMapConeFootprintPaddingM, kMapConeFootprintPaddingM})
                    for (double dy : {-kMapConeFootprintPaddingM, kMapConeFootprintPaddingM})
                        padded_vertices.emplace_back(p.x() + dx, p.y() + dy);
            }
    auto footprint = footprintHull(std::move(padded_vertices));
    return {ObjectBounds{{float(center.x()), float(center.y()), float(center.z())},
                         {float(2 * half.x()), float(2 * half.y()), float(2 * half.z())}},
            false, std::move(footprint)};
}

std::vector<Eigen::Vector2d> boundMapConeGroundContact(
    const Detection2D& detection, const CameraCalibration& camera,
    const RigidTransform& world_to_camera, const RigidTransform& world_to_lidar,
    const Eigen::Vector3d& map_min, const Eigen::Vector3d& map_max,
    double floor_z, const Eigen::Vector3d& seed_world)
{
    const bool touches_left = detection.xmin <= kImageEdgePaddingPx;
    const bool touches_right = detection.xmax >= camera.width - kImageEdgePaddingPx;
    const double seed_tolerance = touches_left || touches_right
        ? kMapGroundSlabHalfHeightM : kMapInteriorSeedHeightToleranceM;
    if ((touches_left && touches_right) || detection.ymin <= kImageEdgePaddingPx ||
        detection.ymax >= camera.height - kImageEdgePaddingPx ||
        !std::isfinite(floor_z) || !seed_world.allFinite() ||
        std::abs(seed_world.z() - floor_z) > seed_tolerance)
        return {};

    Eigen::Vector3d floor_min = map_min;
    Eigen::Vector3d floor_max = map_max;
    floor_min.z() = floor_z - kMapGroundSlabHalfHeightM;
    floor_max.z() = floor_z + kMapGroundSlabHalfHeightM;
    auto candidate = boundMapConeFrustum(
        detection, camera, world_to_camera, world_to_lidar, floor_min, floor_max);
    const Eigen::Vector2d seed_xy = seed_world.head<2>();
    for (std::size_t i = 0; i < candidate.footprint.size(); ++i) {
        const auto& a = candidate.footprint[i];
        const auto& b = candidate.footprint[(i + 1) % candidate.footprint.size()];
        const double side = (b.x() - a.x()) * (seed_xy.y() - a.y()) -
                            (b.y() - a.y()) * (seed_xy.x() - a.x());
        if (side < -1e-8)
            return {};
    }
    return std::move(candidate.footprint);
}
