#include "prove/detections.hpp"
#include "scenarios.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace prove::planning;

namespace {
// These stand-ins have the fields used from the ROS 2 Detection3DArray; actual
// ROS message generation and a live subscriber require a ROS installation.
struct Stamp { std::int32_t sec = 0; std::uint32_t nanosec = 0; };
struct Header { Stamp stamp; std::string frame_id; };
struct Vec { double x = 0, y = 0, z = 0; };
struct Quat { double x = 0, y = 0, z = 0, w = 1; };
struct Pose3 { Vec position; Quat orientation; };
struct BBox { Pose3 center; Vec size; };
struct Hypothesis { std::string class_id; double score; };
struct HypothesisPose { Hypothesis hypothesis; };
struct MessageDetection { Header header; std::vector<HypothesisPose> results; BBox bbox; std::string id; };
struct MessageArray { Header header; std::vector<MessageDetection> detections; };

void check(bool value, const std::string& message) {
    if (!value) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
void failed(const GridBuildResult& result, const std::string& message) {
    check(!result.success && !result.reason.empty() && result.grid.cells.empty(), message);
}
std::size_t index(const OccupancyGrid& grid, double x, double y) {
    const auto col = static_cast<std::size_t>(std::floor((x - grid.origin_x) / grid.resolution));
    const auto row = static_cast<std::size_t>(std::floor((y - grid.origin_y) / grid.resolution));
    return row * grid.width + col;
}
}

int main() {
    OccupancyGrid base;
    base.width = 40; base.height = 40; base.resolution = 0.5;
    base.origin_x = 0; base.origin_y = 0;
    base.cells.assign(base.width * base.height, 0);
    base.cells[index(base, 18.25, 18.25)] = -1;
    base.cells[index(base, 3.25, 3.25)] = 100;
    const auto original = base.cells;

    const Header ros_header{{100, 0}, "map"};
    MessageArray message;
    message.header = ros_header;
    MessageDetection detection;
    detection.header = ros_header;
    detection.id = "object-1";
    detection.results.push_back({{"unknown", 0.0}});
    detection.bbox.center.position = {8, 10, 1};
    const double q = std::sqrt(0.5);
    detection.bbox.center.orientation = {0, 0, q, q};
    detection.bbox.size = {2, 1, 2};
    message.detections.push_back(detection);
    const DetectionHeader snapshot{"map", {100, 0}};
    const DetectionTiming timing{{100, 200000000}, 0.5, 0.05, 0.1};

    auto batch = fromVisionDetection3DArray(message);
    check(batch.detections.size() == 1 && batch.detections[0].id == "object-1" &&
          batch.detections[0].hypotheses[0].class_id == "unknown", "ROS fields must be copied");
    auto out = overlayDetections3D(base, snapshot, batch, timing);
    check(out.success, "valid rotated box should be rasterized: " + out.reason);
    check(out.grid.cells[index(base, 7.75, 10.75)] == 100, "90-degree box must cover its rotated long side");
    check(out.grid.cells[index(base, 9.25, 10.25)] == 0, "box must respect its rotated short side");
    check(out.grid.cells[index(base, 18.25, 18.25)] == -1 &&
          out.grid.cells[index(base, 3.25, 3.25)] == 100, "overlay must preserve unknown and occupied cells");
    check(base.cells == original, "overlay must not mutate the input grid");

    auto tilted = batch;
    tilted.detections[0].orientation = {0, q, 0, q};
    tilted.detections[0].size = {2, 1, 4};
    out = overlayDetections3D(base, snapshot, tilted, timing);
    check(out.success, "pitched box should project successfully: " + out.reason);
    check(out.grid.cells[index(base, 9.75, 10.25)] == 100,
          "projection must include the box's tilted vertical dimension");
    check(out.grid.cells[index(base, 10.75, 10.25)] == 0, "unrelated space must stay unchanged");

    auto empty = batch;
    empty.detections.clear();
    out = overlayDetections3D(base, snapshot, empty, timing);
    check(out.success && out.grid.cells == base.cells, "no detections must not invent free space");
    auto unknown = base;
    unknown.cells.assign(unknown.cells.size(), -1);
    out = overlayDetections3D(unknown, snapshot, empty, timing);
    check(out.success && !plan(out.grid, {5,10,0}, {15,10,0}).success,
          "an empty detection list must not make an unknown map driveable");

    auto bad = batch;
    bad.header.frame_id = "camera";
    failed(overlayDetections3D(base, snapshot, bad, timing), "wrong array frame must fail");
    bad = batch; bad.detections[0].header.frame_id = "camera";
    failed(overlayDetections3D(base, snapshot, bad, timing), "wrong detection frame must fail");
    bad = batch; bad.detections[0].header.stamp.sec = 99;
    failed(overlayDetections3D(base, snapshot, bad, timing), "stale detection must fail");
    bad = batch; bad.header.stamp.nanosec = 500000000;
    failed(overlayDetections3D(base, snapshot, bad, timing), "future array must fail");
    bad = batch; bad.detections[0].header.stamp.nanosec = 150000000;
    failed(overlayDetections3D(base, snapshot, bad, timing), "unsynchronized detection must fail");
    bad = batch; bad.detections[0].header.stamp.nanosec = 1000000000;
    failed(overlayDetections3D(base, snapshot, bad, timing), "invalid timestamp must fail");
    bad = batch; bad.detections[0].orientation = {};
    failed(overlayDetections3D(base, snapshot, bad, timing), "zero quaternion must fail");
    bad = batch; bad.detections[0].size.z = 0;
    failed(overlayDetections3D(base, snapshot, bad, timing), "zero size must fail");
    bad = batch; bad.detections[0].center.x = std::numeric_limits<double>::quiet_NaN();
    failed(overlayDetections3D(base, snapshot, bad, timing), "non-finite box must fail");
    failed(overlayDetections3D(base, snapshot, batch, {}), "timing limits must be explicitly set");

    // End-to-end: the same message fields create a grid that makes the planner
    // avoid an obstacle on the original straight course.
    const auto road = buildOccupancyGrid(scenarios::road_geometry, scenarios::road);
    check(road.success, "test road should build");
    bad = batch;
    bad.detections[0].center = {15, 10, 1};
    bad.detections[0].size = {1.5, 1.5, 2};
    bad.detections[0].orientation = {0, 0, 0, 1};
    out = overlayDetections3D(road.grid, snapshot, bad, timing);
    check(out.success, "detected obstacle must enter the road grid");
    const auto path = plan(out.grid, scenarios::road_start, scenarios::road_goal);
    check(path.success && !path.path.empty(), "planner should find a detour");
    bool moved_aside = false;
    for (const auto& point : path.path) moved_aside |= std::abs(point.pose.y - 10) > 2.0;
    check(moved_aside, "detected obstacle should change the route");
    std::cout << "Detection adapter tests passed\n";
}
