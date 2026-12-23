#include "prove/path_stability.hpp"
#include "prove/simulation.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <vector>

using namespace prove::planning;

int main() {
    // Synthetic demo only: these perturbation amplitudes are not sensor error
    // measurements and the assumed visible rectangle is not real coverage.
    const GridGeometry area{80, 24, 0.5, 0.0, -6.0};
    const Pose current{5, 0, 0}, destination{35, 0, 0};
    const double horizon_m = 10.0;
    Config planner_config;
    planner_config.previous_path_weight = 1.0;
    const StabilityConfig stability_config{5.0, 0.25, 2.0};
    std::mt19937 generator(2026);
    const auto sample = [&]() {
        return static_cast<double>(generator()) / static_cast<double>(generator.max()) * 2.0 - 1.0;
    };
    std::vector<PathPoint> previous;
    std::cout << "trial,obstacle_dx_m,obstacle_dy_m,obstacle_dyaw_rad,success,expansions,plan_ms,"
                 "compared_m,max_lateral_m,max_heading_rad,status\n";
    for (int trial = 0; trial < 21; ++trial) {
        const double dx = trial == 0 ? 0.0 : 0.1 * sample();
        const double dy = trial == 0 ? 0.0 : 0.1 * sample();
        const double dyaw = trial == 0 ? 0.0 : 0.03 * sample();
        const DetectionTime stamp{100 + trial, 0};
        const DetectionHeader header{"sim_map", stamp};
        const DetectionTiming timing{stamp, 0.5, 0.05, 0.1};
        DetectionBox3D box;
        box.header = header; box.center = {13 + dx, dy, 1}; box.size = {1, 1, 2};
        box.orientation = {0, 0, std::sin(dyaw / 2), std::cos(dyaw / 2)};
        DetectionBatch detections{header, {box}};
        const auto grid = buildAssumedDemoGrid(area, header, detections, timing);
        if (!grid.success) {
            std::cerr << "test grid failed: " << grid.reason << '\n';
            return 1;
        }
        const auto start = std::chrono::steady_clock::now();
        const auto result = planToDestination(grid.grid, current, destination, horizon_m, planner_config, previous);
        const double elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        std::cout << std::fixed << std::setprecision(5) << trial << ',' << dx << ',' << dy << ',' << dyaw << ',';
        if (result.status != DestinationStatus::path_ready) {
            std::cout << "0," << result.path.expanded << ',' << elapsed_ms << ",,,,no_path\n";
            previous.clear(); // Never compare against an invalid or stale path.
            continue;
        }
        std::cout << "1," << result.path.expanded << ',' << elapsed_ms << ',';
        if (!previous.empty()) {
            const auto stability = measurePathStability(previous, result.path.path, current, stability_config);
            if (stability.success) {
                std::cout << stability.compared_length_m << ',' << stability.max_lateral_difference_m << ','
                          << stability.max_heading_difference_rad << ",compared\n";
            } else {
                std::cout << ",,,comparison_unavailable\n";
            }
        } else {
            std::cout << ",,,no_previous_path\n";
        }
        previous = result.path.path;
    }
}
