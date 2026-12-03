#include "prove/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

using namespace prove::planning;

int main() {
    // Example Isaac Sim coordinates, not a measured or detected course.
    // Configure these to enclose the intended simulation area in its map frame.
    const GridGeometry area{80, 24, 0.5, 0.0, -6.0}; // 40 m x 12 m
    const Pose current{5.0, 0.0, 0.0};
    const Pose final_destination{35.0, 0.0, 0.0};
    const double horizon_m = 10.0;
    const Config config; // Illustrative vehicle dimensions; configure for the simulation.

    // A real adapter supplies a fresh pose and Detection3DArray every update.
    // These two snapshots are fabricated to demonstrate the data flow only.
    for (int update = 0; update < 2; ++update) {
        const DetectionTime stamp{100 + update, 0};
        const DetectionHeader header{"sim_map", stamp};
        const DetectionTiming timing{stamp, 0.5, 0.05, 0.1}; // Example limits only.
        DetectionBatch batch{header, {}};
        if (update == 1) {
            DetectionBox3D obstacle;
            obstacle.header = header;
            obstacle.center = {13.0, 0.0, 1.0};
            obstacle.size = {1.0, 1.0, 2.0};
            obstacle.orientation = {0.0, 0.0, 0.0, 1.0};
            obstacle.id = "simulated-obstacle";
            batch.detections.push_back(obstacle);
        }
        const auto grid = buildAssumedDemoGrid(area, header, batch, timing);
        if (!grid.success) {
            std::cerr << "No valid grid; clear the path and stop: " << grid.reason << '\n';
            return 1;
        }
        const auto result = planToDestination(grid.grid, current, final_destination,
                                              horizon_m, config);
        if (result.status == DestinationStatus::no_path) {
            std::cerr << "No valid path; clear the path and stop: " << result.path.reason << '\n';
            return 1;
        }
        if (result.status == DestinationStatus::destination_reached) {
            std::cout << "Final destination reached\n";
            break;
        }
        double max_offset = 0.0;
        for (const auto& point : result.path.path)
            max_offset = std::max(max_offset, std::abs(point.pose.y - current.y));
        const auto& endpoint = result.path.path.back().pose;
        std::cout << (update ? "With obstacle" : "Open simulated area")
                  << ": " << result.path.path.size() << " path points, endpoint ("
                  << endpoint.x << ", " << endpoint.y << "), max sideways movement "
                  << max_offset << " m\n";
    }
}
