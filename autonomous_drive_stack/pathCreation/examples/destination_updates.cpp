#include "prove/planner.hpp"

#include <iostream>

using namespace prove::planning;

int main() {
    OccupancyGrid map;
    map.width = 80; map.height = 40; map.resolution = 0.5;
    map.origin_x = -5.0; map.origin_y = -10.0;
    map.cells.assign(map.width * map.height, 0);

    // In the real integration, these are supplied by localization and fusion
    // in the same frame as the latest map. The destination stays fixed.
    Pose current{0.0, 0.0, 0.0};
    const Pose destination{24.0, 0.0, 0.0};
    const double horizon_m = 8.0; // Example only; configure for available coverage.
    Config config; // Replace example dimensions with measured vehicle values.

    for (int update = 0; update < 8; ++update) {
        auto result = planToDestination(map, current, destination, horizon_m, config);
        if (result.status == DestinationStatus::no_path) {
            std::cout << "Clear previous path and stop: " << result.path.reason << '\n';
            return 1;
        }
        if (result.status == DestinationStatus::destination_reached) {
            std::cout << "Final destination reached at x=" << current.x << '\n';
            return 0;
        }
        const auto& endpoint = result.path.path.back().pose;
        std::cout << "New local path from x=" << current.x << " to x=" << endpoint.x
                  << " (final destination x=" << destination.x << ")\n";
        // Demonstration only: a real system gets a fresh pose from localization
        // and sends the path to controls; it does not teleport to the endpoint.
        current = endpoint;
    }
    std::cerr << "Destination not reached within demonstration updates\n";
    return 1;
}
