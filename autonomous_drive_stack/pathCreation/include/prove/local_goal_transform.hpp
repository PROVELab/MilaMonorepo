#pragma once

#include "prove/planner.hpp"

#include <cmath>
#include <stdexcept>

namespace prove::planning {

// Transform an absolute map goal into a vehicle-mounted sensor frame.
// `body_in_map` is the localized body/IMU pose. `sensor_in_body` is the
// sensor origin and its axes expressed in the body frame. For the Isaac Ouster
// calibration, sensor_in_body.yaw is pi: body-forward points along -Ouster X.
inline Pose mapGoalToSensor(const Pose& body_in_map, const Pose& goal_in_map,
                            const Pose& sensor_in_body) {
    const auto finite = [](double value) { return std::isfinite(value); };
    for (double value : {body_in_map.x, body_in_map.y, body_in_map.yaw,
                         goal_in_map.x, goal_in_map.y, goal_in_map.yaw,
                         sensor_in_body.x, sensor_in_body.y, sensor_in_body.yaw}) {
        if (!finite(value)) throw std::invalid_argument("goal transform requires finite poses");
    }
    const double cb = std::cos(body_in_map.yaw), sb = std::sin(body_in_map.yaw);
    const double dx_map = goal_in_map.x - body_in_map.x;
    const double dy_map = goal_in_map.y - body_in_map.y;
    // R(-body_yaw): map displacement -> vehicle body displacement.
    const double x_body = cb * dx_map + sb * dy_map - sensor_in_body.x;
    const double y_body = -sb * dx_map + cb * dy_map - sensor_in_body.y;
    // R(sensor_yaw): vehicle body displacement -> sensor displacement.
    const double cs = std::cos(sensor_in_body.yaw), ss = std::sin(sensor_in_body.yaw);
    return {cs * x_body - ss * y_body, ss * x_body + cs * y_body,
            std::remainder(goal_in_map.yaw - body_in_map.yaw + sensor_in_body.yaw,
                           2.0 * std::acos(-1.0))};
}

}  // namespace prove::planning
