#pragma once

#include "sensorFusion/Projection.hpp"

// Pick the in-box point nearest the pixel center. Returns original LiDAR XYZ.
std::optional<Point3D> associateDetection(
    const Detection2D& detection, const std::vector<ProjectedPoint>& points);
