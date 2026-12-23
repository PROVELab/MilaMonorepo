#include "sensorFusion/Association.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

int main() {
    const CameraCalibration camera{100, 100, 100, 100, 200, 200};
    const RigidTransform transform;
    Detection2D box{};
    box.xmin = 90; box.xmax = 110; box.ymin = 90; box.ymax = 110;

    // Exercise projection and association together: center wins regardless of
    // input order or LiDAR range; points behind/outside the image are rejected.
    const std::vector<Point3D> cloud{
        {0.05f, 0, 1}, {0, 0, 5}, {0, 0, -1}, {20, 0, 1},
        {std::numeric_limits<float>::quiet_NaN(), 0, 1}};
    auto projected = projectCloud(cloud, camera, transform);
    require(projected.size() == 2, "projection must reject invalid/behind/outside points");
    auto result = associateDetection(box, projected);
    require(result && result->position.z == 5, "nearest box-center pixel must win");
    require(!associateDetection(box, {}), "empty cloud must have no match");

    box.xmin = 120; box.xmax = 130;
    require(!associateDetection(box, projected), "points outside box must not match");
    box.xmin = 110; box.xmax = 90;
    require(!associateDetection(box, projected), "inverted box must not match");
    box.xmin = std::numeric_limits<float>::quiet_NaN();
    require(!associateDetection(box, projected), "nonfinite box must not match");

    // Rotation maps LiDAR-forward X to optical Z; returned XYZ stays in LiDAR frame.
    RigidTransform front;
    front.rotation << 0, -1, 0, 0, 0, -1, 1, 0, 0;
    box.xmin = 90; box.xmax = 110;
    projected = projectCloud({{5, 0, 0}}, camera, front);
    result = associateDetection(box, projected);
    require(result && result->position.x == 5 && result->position.z == 0, "association must retain source-frame XYZ");

    // A nearby foreground group, a distant background point at the box center,
    // and a same-depth point outside the box. Only the foreground bounds count.
    projected = projectCloud({{0, 0, 5}, {-0.2f, -0.1f, 4.8f}, {0.3f, 0.4f, 5.2f},
                              {0, 0, 12}, {0.8f, 0, 5}}, camera, transform);
    result = associateDetection(box, projected);
    require(result && result->bounds && result->support_points == 3,
            "dimensions must exclude distant background and out-of-box points");
    auto close = [](float a, float b) { return std::abs(a - b) < 1e-5f; };
    require(close(result->bounds->size.x, 0.5f) && close(result->bounds->size.y, 0.5f) &&
            close(result->bounds->size.z, 0.4f), "size must be full XYZ max-minus-min extents");
    require(close(result->position.x, 0.05f) && close(result->position.y, 0.15f) &&
            close(result->position.z, 5), "position must become the bounds midpoint");
    require(close(result->bounds->center.x, result->position.x), "box center must agree with position");

    result = associateDetection(box, projected, {0.5, 4});
    require(result && !result->bounds && result->support_points == 3 &&
            result->position.x == 0 && result->position.z == 5,
            "insufficient support must preserve seed and leave dimensions unknown");
    result = associateDetection(box, projected, {0.0, 3});
    require(result && !result->bounds && result->support_points == 1,
            "zero tolerance must retain only exactly matching optical depth");

    // With a rotated camera, dimensions must stay aligned with LiDAR XYZ,
    // rather than accidentally reporting camera optical extents.
    projected = projectCloud({{5, 0, 0}, {4.8f, 0.2f, 0.1f}, {5.2f, -0.3f, -0.4f}}, camera, front);
    result = associateDetection(box, projected);
    require(result && result->bounds && close(result->bounds->size.x, 0.4f) &&
            close(result->bounds->size.y, 0.5f) && close(result->bounds->size.z, 0.5f),
            "depth filtering must use optical Z while bounds use original LiDAR axes");

    projected.front().lidar_xyz.x = std::numeric_limits<float>::quiet_NaN();
    result = associateDetection(box, projected);
    require(result && !result->bounds && result->support_points == 2,
            "nonfinite points must not contribute to seed or dimensions");
    for (const auto options : {AssociationOptions{-0.1, 3}, AssociationOptions{0.5, 2},
                              AssociationOptions{std::numeric_limits<double>::infinity(), 3}}) {
        bool rejected = false;
        try { associateDetection(box, projected, options); }
        catch (const std::invalid_argument&) { rejected = true; }
        require(rejected, "invalid dimension options must be rejected");
    }
    std::cout << "Projection and association checks passed\n";
}
