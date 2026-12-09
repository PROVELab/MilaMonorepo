#pragma once

#include "sensorFusion/Projection.hpp"

#include <Eigen/Geometry>
#include <array>
#include <stdexcept>
#include <string_view>

namespace mila::sensor_fusion {

// Measured mounting poses in the saved PhysX Mila calibration scene
// (mila_calibrated.usda).  Values are extracted from the composed stage with
// UsdGeom.XformCache, relative to /Mila/Mila_Root/OS1/sensor.  Camera prim
// axes are USD (+X right, +Y up, -Z forward), not ROS optical.
inline RigidTransform isaacSimCameraExtrinsic(std::size_t camera) {
    RigidTransform result;
    switch (camera) {
    case 0: // Front
        result.rotation << 0.03042749312778259, -0.9995369766356614, 4.996003610813204e-16,
                           1.609823385706477e-15, -4.440892098500626e-16, -1.0,
                           0.9995369766356614, 0.0304274931277827, 1.7763568394002505e-15;
        result.translation = Eigen::Vector3d(-0.003172218939871832, -0.005235437281674855, -0.20504167543552546);
        break;
    case 1: // Left
        result.rotation << 0.975684269776352, 0.21862165219008664, 0.015645411616941923,
                           0.008799191767746212, 0.03225404384477226, -0.9994409691822194,
                           -0.21900406374134063, 0.975276499178226, 0.029546069373818984;
        result.translation = Eigen::Vector3d(-0.31985546923136643, 0.040213777076745165, -0.02022345668137302);
        break;
    case 2: // Right
        result.rotation << -0.8566671612855667, -0.5158695327066031, 7.438494264988552e-15,
                           -4.440892098500628e-15, -7.216449660063519e-15, -1.0,
                           0.5158695327066029, -0.8566671612855666, 3.774758283725532e-15;
        result.translation = Eigen::Vector3d(0.241278473830002, -0.04753890512737035, -0.20853143955299858);
        break;
    default:
        throw std::out_of_range("unknown Isaac Sim camera");
    }
    return result;
}

inline constexpr std::array<std::string_view, 3> isaacSimCameraFrames{
    "Front_camera", "left_camera", "sim_camera"};

} // namespace mila::sensor_fusion
