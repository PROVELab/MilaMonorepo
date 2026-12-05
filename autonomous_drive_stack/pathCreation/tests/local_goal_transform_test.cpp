#include "prove/local_goal_transform.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

using prove::planning::Pose;
using prove::planning::mapGoalToSensor;

void check(bool value, const char* message) {
    if (!value) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
bool close(double a, double b) { return std::abs(a - b) < 1e-9; }

int main() {
    constexpr double pi = 3.14159265358979323846;
    // Vehicle faces map north; a map-north goal is 10 m in body-forward.
    // Isaac Ouster X points opposite body-forward, hence -10 sensor X.
    const auto front = mapGoalToSensor({10, 4, pi / 2}, {10, 14, pi / 2}, {0, 0, pi});
    check(close(front.x, -10) && close(front.y, 0), "forward goal transform is wrong");
    check(close(std::abs(front.yaw), pi), "sensor-frame goal yaw is wrong");

    // Sensor one metre forward of the localization origin reduces the range.
    const auto offset = mapGoalToSensor({0, 0, 0}, {5, 0, 0}, {1, 0, pi});
    check(close(offset.x, -4) && close(offset.y, 0), "sensor lever-arm must be applied");
    std::cout << "Local goal transform tests passed\n";
}
