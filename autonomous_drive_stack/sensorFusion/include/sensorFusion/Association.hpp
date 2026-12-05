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

// Seed: in-box point nearest the pixel center. Bounds: in-box points within
// depth_tolerance of the seed's camera_depth. No clustering/ground removal.
// With insufficient support, preserve the seed position but leave bounds empty.
std::optional<AssociatedDetection> associateDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points,
    const AssociationOptions& options = {});
