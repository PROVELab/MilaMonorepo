// Plan one path across a known area and write it as a CSV for the controller.
//
// Bridge for testing planning + control together in Isaac Sim before the ROS
// nodes exist. Everything is in the stage's world frame: the start pose is the
// car's REAR AXLE, obstacles are circles (cones), and the drivable area is an
// axis-aligned rectangle whose edges are treated as walls.
//
//   plan_to_csv --start X Y YAW_DEG --goal X Y [--goal-yaw DEG]
//               --area XMIN YMIN XMAX YMAX [--cones cones.csv] [--res 0.25]
//               [--out plan.csv]
//
// cones.csv has a header line, then "x,y,radius" per obstacle (metres).
// plan.csv gets a header "x,y" and one rear-axle point per line, which is what
// control/isaac/run_purepursuit.py --path-file reads.

#include "prove/grid_builder.hpp"
#include "prove/planner.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace prove::planning;

namespace {

constexpr double kDeg = M_PI / 180.0;

[[noreturn]] void usage(const std::string& why) {
    std::cerr << "error: " << why << "\n\n"
              << "usage: plan_to_csv --start X Y YAW_DEG --goal X Y [--goal-yaw DEG]\n"
              << "                   --area XMIN YMIN XMAX YMAX [--cones cones.csv]\n"
              << "                   [--res 0.25] [--out plan.csv]\n";
    std::exit(2);
}

double num(int argc, char** argv, int i) {
    if (i >= argc) usage(std::string("missing value after ") + argv[i - 1]);
    char* end = nullptr;
    const double v = std::strtod(argv[i], &end);
    if (end == argv[i] || *end != '\0') usage(std::string("not a number: ") + argv[i]);
    return v;
}

std::vector<CircleObstacle> readCones(const std::string& path) {
    std::ifstream in(path);
    if (!in) usage("cannot open " + path);
    std::vector<CircleObstacle> out;
    std::string line;
    std::getline(in, line);  // header
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string a, b, c;
        if (!std::getline(ss, a, ',') || !std::getline(ss, b, ',') || !std::getline(ss, c, ','))
            usage("expected x,y,radius in " + path + ": " + line);
        out.push_back({{std::stod(a), std::stod(b)}, std::stod(c)});
    }
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    Pose start, goal;
    bool have_start = false, have_goal = false, have_area = false, have_goal_yaw = false;
    double xmin = 0, ymin = 0, xmax = 0, ymax = 0, res = 0.25;  // 0.1 m is ~40x slower for the same route
    std::string cones_path, out_path = "plan.csv";

    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--start") {
            start = {num(argc, argv, i + 1), num(argc, argv, i + 2), num(argc, argv, i + 3) * kDeg};
            i += 3; have_start = true;
        } else if (a == "--goal") {
            goal.x = num(argc, argv, i + 1); goal.y = num(argc, argv, i + 2);
            i += 2; have_goal = true;
        } else if (a == "--goal-yaw") {
            goal.yaw = num(argc, argv, ++i) * kDeg; have_goal_yaw = true;
        } else if (a == "--area") {
            xmin = num(argc, argv, i + 1); ymin = num(argc, argv, i + 2);
            xmax = num(argc, argv, i + 3); ymax = num(argc, argv, i + 4);
            i += 4; have_area = true;
        } else if (a == "--cones") {
            if (++i >= argc) usage("missing file after --cones");
            cones_path = argv[i];
        } else if (a == "--res") {
            res = num(argc, argv, ++i);
        } else if (a == "--out") {
            if (++i >= argc) usage("missing file after --out");
            out_path = argv[i];
        } else {
            usage("unknown argument " + a);
        }
    }
    if (!have_start || !have_goal || !have_area) usage("--start, --goal and --area are required");
    if (xmax <= xmin || ymax <= ymin || res <= 0) usage("bad --area or --res");

    // Grid: the rectangle, padded by one cell so its edge cells are inside the
    // map. buildOccupancyGrid blocks cells touching the polygon boundary.
    GridGeometry geo;
    geo.resolution = res;
    geo.origin_x = xmin - res;
    geo.origin_y = ymin - res;
    geo.width = static_cast<std::size_t>(std::ceil((xmax - xmin) / res)) + 2;
    geo.height = static_cast<std::size_t>(std::ceil((ymax - ymin) / res)) + 2;
    const Polygon area{{xmin, ymin}, {xmax, ymin}, {xmax, ymax}, {xmin, ymax}, {xmin, ymin}};
    const auto cones = cones_path.empty() ? std::vector<CircleObstacle>{} : readCones(cones_path);

    const auto built = buildOccupancyGrid(geo, area, cones);
    if (!built.success) {
        std::cerr << "grid build failed: " << built.reason << '\n';
        return 1;
    }

    Config cfg;  // Mila geometry: 2.78 m wheelbase, 0.5 rad steer, 5.09 m R_min
    cfg.require_goal_yaw = have_goal_yaw;

    const auto t0 = std::chrono::steady_clock::now();
    const auto result = plan(built.grid, start, goal, cfg);
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();

    std::cout << "grid " << geo.width << " x " << geo.height << " @ " << res << " m, "
              << cones.size() << " cones\n";
    if (!result.success) {
        std::cerr << "NO PATH (" << result.reason << ") after " << result.expanded
                  << " expansions, " << ms << " ms\n";
        return 1;
    }

    double min_r = 1e9;
    for (const auto& p : result.path)
        if (std::abs(p.curvature) > 1e-9) min_r = std::min(min_r, 1.0 / std::abs(p.curvature));
    const auto& end = result.path.back();
    std::cout << "path: " << result.path.size() << " points, " << end.arc_length << " m, "
              << "tightest turn R = " << min_r << " m, planned in " << ms << " ms\n"
              << "ends at (" << end.pose.x << ", " << end.pose.y << "), heading "
              << end.pose.yaw / kDeg << " deg\n";

    std::ofstream out(out_path);
    out << "x,y\n";
    out.precision(6);
    out << std::fixed;
    for (const auto& p : result.path) out << p.pose.x << ',' << p.pose.y << '\n';
    std::cout << "wrote " << out_path << '\n';
    return 0;
}