#pragma once

#include "sensorFusion/Projection.hpp"

#include <Eigen/Geometry>
#include <array>
#include <stdexcept>
#include <string_view>

namespace mila::sensor_fusion
{

    // Authored mounting poses in Prove_sim.usd, SHA256
    // 63acd1eadc139313fd3f87ea628525a8dd09f8ed313953ca0245263dc964963e.
    // These are relative to /Root/Car, whose unitsResolve scale is 0.0254.
    // Camera prim axes are USD (+X right, +Y up, -Z forward), not ROS optical.
    inline RigidTransform isaacSimCameraExtrinsic(std::size_t camera)
    {
        struct Pose
        {
            Eigen::Vector3d position_inches;
            Eigen::Quaterniond usd_orientation; // w, x, y, z
        };
        const std::array<Pose, 3> poses{{
            {{23.435095842623696, 77.45893127991394, 132.88426983362731},
             {0.48610204796864803, 0.4861020479686481, 0.5135219556753988, 0.5135219556753988}},
            {{26.95106545685885, 71.07784544645021, 132.8983246536203},
             {0.09713621064902954, 0.08017760999825606, 0.7015489254875952, 0.7014023186324063}},
            {{25.440367830536314, 83.15580450586044, 132.6456476041652},
             {0.6399290926569263, 0.639929092656931, 0.30081681530672283, 0.3008168153067263}},
        }};
        if (camera >= poses.size())
            throw std::out_of_range("unknown Isaac Sim camera");

        // /Root/Car/lidar has identity orientation and compensates the inch scale.
        // /lidar/sensor is the actual scan origin, 0.03622 m above the housing.
        const Eigen::Vector3d lidar_position =
            Eigen::Vector3d(44.50877546156897, 77.33813781277826, 137.4808102855202) * 0.0254 +
            Eigen::Vector3d(0, 0, 0.0362199991941452 * 39.370079040527344 * 0.0254);
        const auto &pose = poses[camera];
        const Eigen::Matrix3d usd_to_optical = Eigen::Vector3d(1, -1, -1).asDiagonal();
        RigidTransform result;
        result.rotation = usd_to_optical * pose.usd_orientation.normalized().toRotationMatrix().transpose();
        result.translation = result.rotation * (lidar_position - pose.position_inches * 0.0254);
        // Do not invert the camera prim's scale: XYZ is already in metric sensor
        // coordinates. Scale locates the mounts; it does not change physical axes.
        return result;
    }

    inline constexpr std::array<std::string_view, 3> isaacSimCameraFrames{
        "Front_camera", "left_camera", "sim_camera"};

    inline RigidTransform isaacMapCameraExtrinsic(std::size_t camera)
    {
        // Composed Map.usda transforms from the LiDAR scan origin to each
        // camera's optical frame. Camera order is front, left, right.
        static const std::array<Eigen::Vector3d, 3> translations_m{{
            {-0.032286522, -0.152903325, -0.534225109},
            {-0.395882704, -0.142373523, -0.265395432},
            {0.195135865, -0.159002874, -0.467228278},
        }};

        auto transform = isaacSimCameraExtrinsic(camera);
        transform.rotation.col(0) *= -1.0;
        transform.rotation.col(1) *= -1.0;
        transform.translation = translations_m.at(camera);
        return transform;
    }

} // namespace mila::sensor_fusion
