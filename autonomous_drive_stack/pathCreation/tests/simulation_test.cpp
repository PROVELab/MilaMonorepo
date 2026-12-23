#include "prove/simulation.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

using namespace prove::planning;

namespace {
void check(bool condition, const std::string& message) {
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
std::size_t cellIndex(const OccupancyGrid& map, double x, double y) {
    const auto column = static_cast<std::size_t>(std::floor((x - map.origin_x) / map.resolution));
    const auto row = static_cast<std::size_t>(std::floor((y - map.origin_y) / map.resolution));
    return row * map.width + column;
}
}

int main() {
    const GridGeometry area{80, 24, 0.5, 0.0, -6.0};
    const DetectionHeader header{"sim_map", {100, 0}};
    const DetectionTiming timing{{100, 0}, 0.5, 0.05, 0.1};
    DetectionBatch batch{header, {}};
    const auto open = buildAssumedDemoGrid(area, header, batch, timing);
    check(open.success, "explicit assumed area should build: " + open.reason);
    check(open.grid.cells[cellIndex(open.grid, 8.25, 0.25)] == 0,
          "the demo assumes an empty interior is drivable and visible");
    check(open.grid.cells[cellIndex(open.grid, 0.25, 0.25)] == 100,
          "the assumed area's perimeter must remain blocked");

    const Pose start{5, 0, 0}, goal{35, 0, 0};
    Config cfg;
    cfg.smooth_path = false;
    const auto straight = planToDestination(open.grid, start, goal, 10.0, cfg);
    check(straight.status == DestinationStatus::path_ready, "open demo should provide a local path");

    DetectionBox3D obstacle;
    obstacle.header = header;
    obstacle.center = {13, 0, 1};
    obstacle.size = {1, 1, 2};
    obstacle.orientation = {0, 0, 0, 1};
    batch.detections.push_back(obstacle);
    const auto occupied = buildAssumedDemoGrid(area, header, batch, timing);
    check(occupied.success && occupied.grid.cells[cellIndex(occupied.grid, 13.25, 0.25)] == 100,
          "the detected obstacle must override the assumed free area");
    const auto detour = planToDestination(occupied.grid, start, goal, 10.0, cfg);
    check(detour.status == DestinationStatus::path_ready, "demo should avoid a detected obstacle");
    bool moved_aside = false;
    for (const auto& point : detour.path.path) moved_aside |= std::abs(point.pose.y) > 1.0;
    check(moved_aside, "detected obstacle should change the local path");

    // Under the demo assumption a fresh complete list replaces the previous
    // list. This is not proof that a real, potentially occluded object is gone.
    batch.detections.clear();
    const auto cleared = buildAssumedDemoGrid(area, header, batch, timing);
    check(cleared.success && cleared.grid.cells[cellIndex(cleared.grid, 13.25, 0.25)] == 0,
          "a new simulated snapshot should rebuild the assumed area");
    auto stale = batch;
    stale.header.stamp.sec = 99;
    const auto rejected = buildAssumedDemoGrid(area, header, stale, timing);
    check(!rejected.success && rejected.grid.cells.empty(), "stale input must not yield a grid");
    auto wrong_frame = batch;
    wrong_frame.header.frame_id = "sensor";
    const auto mismatch = buildAssumedDemoGrid(area, header, wrong_frame, timing);
    check(!mismatch.success && mismatch.grid.cells.empty(), "frame mismatch must not yield a grid");
    auto bad_area = area;
    bad_area.width = 0;
    check(!buildAssumedDemoGrid(bad_area, header, batch, timing).success,
          "invalid demo geometry must fail");
    std::cout << "Assumed simulation area tests passed\n";
}
