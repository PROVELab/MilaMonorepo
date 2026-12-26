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
    // A center-pixel background singleton cannot supply dimensions. In the Map
    // test, use the nearest in-box group with measured three-axis support.
    projected = projectCloud({{0, 0, 12}, {-0.2f, -0.1f, 4.8f},
                              {0.3f, 0.4f, 5.2f}, {0.1f, 0.3f, 5}}, camera, transform);
    const auto unsupported = associateDetection(box, projected);
    require(unsupported && !unsupported->bounds, "default association must still report unknown size");
    result = associateMapConeDetection(box, projected);
    require(result && result->bounds && result->support_points == 3 &&
                close(result->position.z, 5), "Map fallback should recover the supported foreground");

    projected = projectCloud({{0, 0, 5}, {0.1f, 0.1f, 5.1f}}, camera, transform);
    result = associateMapConeDetection(box, projected);
    require(result && result->bounds && result->support_points == 2 &&
                close(result->bounds->size.z, 1.9f), "nearby pair should occupy a conservative region");
    projected.pop_back();
    result = associateMapConeDetection(box, projected);
    require(result && !result->bounds, "singleton should still have unknown bounds");
    projected.push_back(projected.front());
    result = associateMapConeDetection(box, projected);
    require(result && !result->bounds, "duplicate returns should not produce bounds");
    projected = projectCloud({{-1, 0, 10}, {1, 0, 10}}, camera, transform);
    result = associateMapConeDetection(box, projected);
    require(result && !result->bounds, "pair spanning more than a Map cone must stay unresolved");

    // The camera points down the lot's world +X axis at 1.4 m above the road.
    const CameraCalibration map_camera{500, 500, 640, 360, 1280, 720};
    RigidTransform world_to_camera = front;
    world_to_camera.translation.y() = 1.4;
    const Eigen::Vector3d map_min(-1.1, -3.1, -0.2);
    const Eigen::Vector3d map_max(42.1, 3.1, 1.1);
    box.xmin = 620; box.xmax = 660; box.ymin = 465; box.ymax = 545;
    auto frustum = boundMapConeFrustum(box, map_camera, world_to_camera, transform, map_min, map_max);
    require(frustum.bounds && !frustum.outside_map, "a near cone must remain an obstacle");
    const auto near = *frustum.bounds;
    require(near.center.x - near.size.x / 2 < 3 && near.center.x + near.size.x / 2 > 3,
            "camera envelope must cover the near cone despite an unknown LiDAR size");
    require(frustum.footprint.size() >= 3, "a near cone must have a footprint");
    const Eigen::Vector2d near_point(3, 0);
    for (std::size_t i = 0; i < frustum.footprint.size(); ++i) {
        const auto& a = frustum.footprint[i];
        const auto& b = frustum.footprint[(i + 1) % frustum.footprint.size()];
        const double cross = (b.x() - a.x()) * (near_point.y() - a.y()) -
                             (b.y() - a.y()) * (near_point.x() - a.x());
        require(cross >= -1e-8, "clipped footprint must keep the near cone covered");
    }

    const Eigen::Vector3d distant_map(12, 3.1, 1.1);
    box.xmin = 620; box.xmax = 660; box.ymin = 366; box.ymax = 382;
    frustum = boundMapConeFrustum(box, map_camera, world_to_camera, transform, map_min, distant_map);
    require(frustum.bounds && !frustum.outside_map, "horizon uncertainty must remain occupied");
    box.xmin = 1100; box.xmax = 1180; box.ymin = 365; box.ymax = 374;
    const Eigen::Vector3d side_map_min(12, -3.1, -0.2);
    frustum = boundMapConeFrustum(box, map_camera, world_to_camera, transform, side_map_min, map_max);
    require(!frustum.bounds && frustum.outside_map, "a disjoint frustum must be excluded");
    require(frustum.footprint.empty(), "an excluded frustum must not add occupied space");
    box.xmax = box.xmin;
    frustum = boundMapConeFrustum(box, map_camera, world_to_camera, transform, map_min, map_max);
    require(!frustum.bounds && !frustum.outside_map, "invalid image geometry must stay unresolved");

    // A cone at the right image edge can still have visible ground contact.
    const Eigen::Vector3d edge_map_min(-1.1, -30.0, -0.2);
    const Eigen::Vector3d edge_map_max(42.1, 3.1, 1.1);
    const Eigen::Vector3d seed(10.0, -12.7, 0.0);
    box.xmin = 1260; box.xmax = 1280; box.ymin = 394; box.ymax = 430;
    const auto ground = [&] (const Eigen::Vector3d& world_seed) {
        return boundMapConeGroundContact(box, map_camera, world_to_camera, transform,
                                        edge_map_min, edge_map_max, 0.0, world_seed);
    };
    const auto contact = ground(seed);
    require(contact.size() >= 3, "a near-floor return must produce an occupied footprint");
    for (const auto& vertex : contact)
        require(vertex.x() > 5.0, "distant ground contact must stay clear of the camera origin");
    require(ground({10.0, -12.7, 0.30}).empty(), "an elevated return must use the full envelope");
    require(ground({10.0, 0.0, 0.0}).empty(), "a return outside the footprint cannot support clipping");
    require(ground({10.0, -12.7, 0.10}).empty(), "a clipped box must meet the tighter seed tolerance");
    box.ymax = 720;
    require(ground(seed).empty(), "vertical truncation must use the full envelope");

    // A fully visible cone blocks the lane 4.5 m in front of the camera.
    const Eigen::Vector3d close_seed(4.5, 0.0, 0.10);
    box.xmin = 617; box.xmax = 663; box.ymin = 433; box.ymax = 523;
    const auto interior = ground(close_seed);
    require(interior.size() >= 3, "a supported interior cone must have a floor footprint");
    for (const double dx : {-0.19, 0.19}) {
        for (const double dy : {-0.19, 0.19}) {
            const Eigen::Vector2d corner(close_seed.x() + dx, close_seed.y() + dy);
            for (std::size_t i = 0; i < interior.size(); ++i) {
                const auto& a = interior[i];
                const auto& b = interior[(i + 1) % interior.size()];
                const double side = (b.x() - a.x()) * (corner.y() - a.y()) -
                                    (b.y() - a.y()) * (corner.x() - a.x());
                require(side >= -1e-8, "the interior footprint must cover the nearby cone base");
            }
        }
    }
    require(ground({4.5, 0.0, 0.13}).empty(), "an interior return above tolerance must stay unresolved");
    require(ground({4.5, 4.0, 0.0}).empty(), "an unrelated interior seed must stay unresolved");
    box.xmin = 0; box.xmax = 1280;
    require(ground(close_seed).empty(), "a box clipped on both sides must use the full envelope");
    std::cout << "Projection and association checks passed\n";
}
