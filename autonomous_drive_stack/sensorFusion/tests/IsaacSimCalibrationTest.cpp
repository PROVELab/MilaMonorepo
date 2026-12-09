#include "sensorFusion/IsaacSimCalibration.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

int main() {
    // Reference values independently extracted from mila_calibrated.usda with
    // USD XformCache and inspect_isaac_frames.py.
    const std::array<Eigen::Vector3d, 3> camera_origins{{
        {0.20504325901912845, 0.003068154041837603, -0.0052354372816745265},
        {0.30729508199865685, 0.0883537362498915, 0.04579309046420099},
        {0.3142703615321021, -0.054173822813814936, -0.047538905127371356},
    }};
    std::array<Eigen::Matrix3d, 3> expected;
    expected[0] << 0.03042749312778259, -0.9995369766356614, 4.996003610813204e-16, 1.609823385706477e-15, -4.440892098500626e-16, -1.0, 0.9995369766356614, 0.0304274931277827, 1.7763568394002505e-15;
    expected[1] << 0.975684269776352, 0.21862165219008664, 0.015645411616941923, 0.008799191767746212, 0.03225404384477226, -0.9994409691822194, -0.21900406374134063, 0.975276499178226, 0.029546069373818984;
    expected[2] << -0.8566671612855667, -0.5158695327066031, 7.438494264988552e-15, -4.440892098500628e-15, -7.216449660063519e-15, -1.0, 0.5158695327066029, -0.8566671612855666, 3.774758283725532e-15;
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
    // The PhysX Mila drives toward +LiDAR X, and Front was mounted forward.
    require(expected[0](2, 0) > 0.99, "front camera must look along positive LiDAR X");
    bool rejected = false;
    try { mila::sensor_fusion::isaacSimCameraExtrinsic(3); }
    catch (const std::out_of_range&) { rejected = true; }
    require(rejected, "invalid camera ID must be rejected");
    std::cout << "Isaac Sim frame and projection checks passed for all three cameras\n";
}
