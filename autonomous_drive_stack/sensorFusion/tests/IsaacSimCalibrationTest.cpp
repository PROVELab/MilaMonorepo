#include "sensorFusion/IsaacSimCalibration.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

int main() {
    // Reference values independently extracted with USD XformCache and
    // inspect_isaac_frames.py, including parent scale and sensor origin offset.
    const std::array<Eigen::Vector3d, 3> camera_origins{{
        {-0.53527146232120959, 0.003068154065246631, -0.1529721269485611},
        {-0.44596583411963664, -0.1590114261047324, -0.15261513452073938},
        {-0.48433755382822952, 0.14776873400428769, -0.15903313157689913},
    }};
    std::array<Eigen::Matrix3d, 3> expected;
    expected[0] << -0.054819195842745062, 0.99849629732270651, 2.2204460492503123e-16, -2.2204460492503123e-16, 4.4408920985006247e-16, -1, -0.99849629732270651, -0.054819195842744903, 4.4408920985006247e-16;
    expected[1] << -0.96827221487142978, 0.24876015902967022, -0.023818085303163528, 0.023766094459910316, -0.0032126765441038421, -0.99971238437039756, -0.24876513152388996, -0.96855978751389216, -0.0028013120043364199;
    expected[2] << 0.63803697451487984, 0.77000572670071654, 7.2719608112947753e-15, 1.6653345369377352e-15, 8.21565038222616e-15, -1, -0.77000572670071654, 0.63803697451488006, 3.9968028886505643e-15;
    const CameraCalibration camera{100, 100, 100, 100, 200, 200};
    for (std::size_t i = 0; i < 3; ++i) {
        const auto transform = mila::sensor_fusion::isaacSimCameraExtrinsic(i);
        require(transform.rotation.isApprox(expected[i], 1e-10), "rotation differs from USD pose");
        require(std::abs(transform.rotation.determinant() - 1) < 1e-12, "rotation must preserve handedness");
        require((transform.rotation * transform.rotation.transpose()).isApprox(Eigen::Matrix3d::Identity(), 1e-12),
                "camera transform must not carry USD scale");
        require((transform.rotation * camera_origins[i] + transform.translation).norm() < 1e-10,
                "camera origin must map to zero; check mount offset/units/sensor height");
        const Eigen::Vector3d forward = expected[i].row(2).transpose();
        const Eigen::Vector3d p = camera_origins[i] + 5 * forward;
        auto pixel = projectPoint({float(p.x()), float(p.y()), float(p.z())}, camera, transform);
        require(pixel && std::abs(pixel->u - 100) < 1e-4 && std::abs(pixel->v - 100) < 1e-4,
                "point on camera viewing axis must project to principal point");
        const Eigen::Vector3d behind = camera_origins[i] - 5 * forward;
        require(!projectPoint({float(behind.x()), float(behind.y()), float(behind.z())}, camera, transform),
                "point behind camera must be rejected");
        const Eigen::Vector3d right = p + expected[i].row(0).transpose();
        pixel = projectPoint({float(right.x()), float(right.y()), float(right.z())}, camera, transform);
        require(pixel && std::abs(pixel->u - 120) < 1e-4, "optical +X must move pixel right");
        const Eigen::Vector3d down = p + expected[i].row(1).transpose();
        pixel = projectPoint({float(down.x()), float(down.y()), float(down.z())}, camera, transform);
        require(pixel && std::abs(pixel->v - 120) < 1e-4, "optical +Y must move pixel down");
    }
    // The scene's car forward direction is approximately -LiDAR X.
    require(expected[0](2, 0) < -0.99, "front camera must look along negative LiDAR X");
    bool rejected = false;
    try { mila::sensor_fusion::isaacSimCameraExtrinsic(3); }
    catch (const std::out_of_range&) { rejected = true; }
    require(rejected, "invalid camera ID must be rejected");
    std::cout << "Isaac Sim frame and projection checks passed for all three cameras\n";
}
