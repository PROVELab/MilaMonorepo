#pragma once

#include "sensorFusion/Projection.hpp"

#include <cstddef>

struct AssociationOptions {
    double depth_tolerance = 0.5; // Optical depth distance from the seed, meters.
    std::size_t min_dimension_points = 3;
};

struct ObjectBounds {
    Point3D center;
    Point3D size; // Full axis-aligned extents in the original LiDAR frame.
};

struct AssociatedDetection {
    Point3D position; // Bounds midpoint when available, otherwise the seed XYZ.
    std::optional<ObjectBounds> bounds;
    std::size_t support_points = 0;
};

struct MapConeFrustum {
    std::optional<ObjectBounds> bounds;
    bool outside_map = false;
    std::vector<Eigen::Vector2d> footprint; // Open, convex perimeter in world XY.
};

// The stationary upright road cone in Map.usda is 0.71 m high with a
// 0.38 m square base. Include floor/height and horizontal pose margins.
inline constexpr double kMapConeFloorToleranceM = 0.03;
inline constexpr double kMapConeTopAboveFloorM = 0.78;
inline constexpr double kMapConeFootprintPaddingM = 0.75; // 0.55 m base diagonal + 0.20 m

// Seed: in-box point nearest the pixel center. Bounds: in-box points within
// depth_tolerance of the seed's camera_depth. No clustering/ground removal.
// With insufficient support, preserve the seed position but leave bounds empty.
std::optional<AssociatedDetection> associateDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points,
    const AssociationOptions& options = {});

// Opt-in for the known yellow_cone asset in Isaac Sim Map.usda. Try another
// measured depth group before modeling two nearby returns as occupied space
// with the asset's maximum diameter. One return still has unknown bounds.
std::optional<AssociatedDetection> associateMapConeDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points,
    const AssociationOptions& options = {});

// Use the camera frustum and the known flat Map cone region, independent of
// the LiDAR seed. Return legacy Ouster bounds and the clipped world footprint,
// or proof of exclusion. An empty footprint without exclusion is inconclusive.
MapConeFrustum boundMapConeFrustum(
    const Detection2D& detection, const CameraCalibration& camera,
    const RigidTransform& world_to_camera, const RigidTransform& world_to_lidar,
    const Eigen::Vector3d& map_min, const Eigen::Vector3d& map_max);

// Map.usda has upright cones on a known flat surface. For an image box
// with both vertical limits visible, use its padded intersection with the
// floor slab if a near-floor LiDAR seed supports that region. A box may
// touch one horizontal edge. Empty means use the full cone envelope.
std::vector<Eigen::Vector2d> boundMapConeGroundContact(
    const Detection2D& detection, const CameraCalibration& camera,
    const RigidTransform& world_to_camera, const RigidTransform& world_to_lidar,
    const Eigen::Vector3d& map_min, const Eigen::Vector3d& map_max,
    double floor_z, const Eigen::Vector3d& seed_world);
