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
    require(result && result->z == 5, "nearest box-center pixel must win");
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
    require(result && result->x == 5 && result->z == 0, "association must retain source-frame XYZ");
    std::cout << "Projection and association checks passed\n";
}
