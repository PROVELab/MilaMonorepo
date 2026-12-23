#include "prove/detections.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <random>
#include <string>

using namespace prove::planning;
namespace {
void check(bool condition, const std::string& message) {
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}

// Independent quaternion-vector rotation; use interior box samples to test the
// rasterizer without making assumptions about a particular discretized outline.
Vector3 rotate(Quaternion q, Vector3 v) {
    const Vector3 t{2 * (q.y*v.z - q.z*v.y), 2 * (q.z*v.x - q.x*v.z), 2 * (q.x*v.y - q.y*v.x)};
    return {v.x + q.w*t.x + q.y*t.z - q.z*t.y,
            v.y + q.w*t.y + q.z*t.x - q.x*t.z,
            v.z + q.w*t.z + q.x*t.y - q.y*t.x};
}
Quaternion orientation(double roll, double pitch, double yaw) {
    const double cr = std::cos(roll/2), sr = std::sin(roll/2);
    const double cp = std::cos(pitch/2), sp = std::sin(pitch/2);
    const double cy = std::cos(yaw/2), sy = std::sin(yaw/2);
    return {sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
            cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy};
}
int cellAt(const OccupancyGrid& grid, double x, double y) {
    const auto col = static_cast<std::size_t>(std::floor((x - grid.origin_x)/grid.resolution));
    const auto row = static_cast<std::size_t>(std::floor((y - grid.origin_y)/grid.resolution));
    check(col < grid.width && row < grid.height, "test sample must lie in map");
    return grid.cells[row * grid.width + col];
}
}

int main() {
    OccupancyGrid base;
    base.width = 100; base.height = 100; base.resolution = 0.25;
    base.origin_x = -12.5; base.origin_y = -12.5;
    base.cells.assign(base.width * base.height, -1);
    const auto original = base.cells;
    const DetectionHeader header{"map", {100, 0}};
    const DetectionTiming timing{{100, 0}, 0.5, 0.05, 0.1}; // Test-only limits.

    // Fixed seed makes regression reproducible. This checks geometric coverage,
    // not planner stability or real-world detection recall.
    std::mt19937 generator(2026);
    std::uniform_real_distribution<double> perturbation(-0.2, 0.2);
    std::uniform_real_distribution<double> yaw(-3.0, 3.0);
    for (int trial = 0; trial < 30; ++trial) {
        DetectionBox3D box;
        box.header = header;
        box.center = {2 + perturbation(generator), perturbation(generator), 1};
        box.size = {2 + perturbation(generator), 1 + perturbation(generator), 2 + perturbation(generator)};
        box.orientation = orientation(perturbation(generator), perturbation(generator), yaw(generator));
        const DetectionBatch batch{header, {box}};
        const auto output = overlayDetections3D(base, header, batch, timing);
        check(output.success, "perturbed 3D detection should project: " + output.reason);
        for (double a : {-0.49, 0.0, 0.49})
            for (double b : {-0.49, 0.0, 0.49})
                for (double c : {-0.49, 0.0, 0.49}) {
                    const Vector3 p = rotate(box.orientation, {a * box.size.x, b * box.size.y, c * box.size.z});
                    check(cellAt(output.grid, box.center.x + p.x, box.center.y + p.y) == 100,
                          "all projected interior obstacle samples must be occupied");
                }
        check(cellAt(output.grid, -10, -10) < 0, "unobserved unrelated space remains unknown");
        check(base.cells == original, "overlay must not alter the input snapshot");
    }

    DetectionBox3D good;
    good.header = header; good.center = {2, 0, 1}; good.size = {1, 1, 2}; good.orientation = {0, 0, 0, 1};
    DetectionBatch batch{header, {good}};
    DetectionTiming boundary = timing;
    boundary.now = {100, 500000000};
    check(overlayDetections3D(base, header, batch, boundary).success,
          "snapshot exactly at the configured age limit should pass");
    boundary.now.nanosec += 1;
    const auto too_old = overlayDetections3D(base, header, batch, boundary);
    check(!too_old.success && too_old.grid.cells.empty(), "snapshot over age limit must fail closed");

    auto bad_box = good;
    bad_box.header.frame_id = "sensor";
    batch.detections.push_back(bad_box);
    const auto mismatch = overlayDetections3D(base, header, batch, timing);
    check(!mismatch.success && mismatch.grid.cells.empty() && base.cells == original,
          "one frame mismatch in a batch must reject the whole update");
    bad_box.header = header;
    bad_box.header.stamp = {99, 0};
    batch.detections[1] = bad_box;
    const auto stale = overlayDetections3D(base, header, batch, timing);
    check(!stale.success && stale.grid.cells.empty() && base.cells == original,
          "one stale detection must reject the whole update");
    std::cout << "Detection perturbation and timing tests passed\n";
}
