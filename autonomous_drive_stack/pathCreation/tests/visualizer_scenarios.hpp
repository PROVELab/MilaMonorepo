#pragma once

#include "scenarios.hpp"

#include <stdexcept>
#include <utility>

namespace prove::planning::scenarios {

struct Scene {
    std::string name, description;
    OccupancyGrid grid;
    Pose start = scenarios::start, goal = scenarios::goal;
    Config config;
    bool planning = true;
    bool expected_local_arrival = true;
    Polygon boundary;
    std::vector<CircleObstacle> circles;
    std::vector<Polygon> polygons;
    std::vector<BoxObstacle> boxes;
};

inline OccupancyGrid checked(GridBuildResult map) {
    if (!map.success) throw std::runtime_error(map.reason);
    return std::move(map.grid);
}

inline std::vector<Scene> visualizerScenes() {
    std::vector<Scene> result;
    Scene s;
    s.name = "Planner / open route";
    s.description = "Open grid from planner_test.cpp. The rear axle should travel straight toward the goal.";
    s.grid = openGrid();
    result.push_back(s);
    s.name = "Planner / obstacle detour";
    s.description = "The test's 1 m square obstacle requires clearance for the whole vehicle, including its safety margin.";
    addDetourObstacle(s.grid);
    result.push_back(s);
    s.name = "Planner / detour without smoothing";
    s.description = "Same obstacle and search, with smooth_path disabled. Compare steering and the route with the previous scene.";
    s.config.smooth_path = false;
    result.push_back(s);
    s.config.smooth_path = true;
    s.name = "Planner / unknown wall";
    s.expected_local_arrival = false;
    s.description = "Unknown cells block the entire map height. The previous detour must be discarded on failure.";
    addUnknownWall(s.grid);
    result.push_back(s);
    s.grid = openGrid();
    addFrontObstacle(s.grid);
    s.name = "Planner / obstacle under front";
    s.description = "The rear axle is free, but the vehicle's front overlaps an obstacle at the start.";
    result.push_back(s);
    s.grid = openGrid();
    s.start = {s.grid.origin_x + 0.1, 0, 0};
    s.name = "Planner / body outside map";
    s.description = "The axle is inside the grid, but the rear of the vehicle extends beyond the known map.";
    result.push_back(s);
    s.start = start;
    s.expected_local_arrival = true;
    s.name = "Planner / restored open map";
    s.description = "Fresh open observation: the route can be used again.";
    result.push_back(s);
    s.config.require_goal_yaw = true;
    s.name = "Planner / goal heading";
    s.description = "Open map with goal heading required, as in the heading-constrained test.";
    result.push_back(s);

    s = Scene{};
    s.start = road_start;
    s.goal = road_goal;
    s.boundary = road;
    s.grid = checked(buildOccupancyGrid(road_geometry, s.boundary));
    s.name = "Grid builder / open road";
    s.description = "Geometry-to-grid-to-planner handoff from grid_builder_test.cpp. Cells touching the road boundary are blocked.";
    result.push_back(s);
    s.circles = road_circles;
    s.grid = checked(buildOccupancyGrid(road_geometry, s.boundary, s.circles));
    s.name = "Grid builder / circle detour";
    s.description = "Exact test circle: center (15, 10), radius 0.75 m. Orange outlines are input geometry; dark cells show rasterization.";
    result.push_back(s);
    s.circles.clear();
    s.polygons = {wall};
    s.config.max_expansions = 15000;
    s.grid = checked(buildOccupancyGrid(road_geometry, s.boundary, {}, s.polygons));
    s.name = "Grid builder / blocking wall";
    s.expected_local_arrival = false;
    s.description = "The test wall spans the road. An unsuccessful result contains no playable path.";
    result.push_back(s);

    s = Scene{};
    s.planning = false;
    s.boundary = area;
    s.circles = circles;
    s.polygons = {obstacle};
    s.grid = checked(buildOccupancyGrid(geometry, s.boundary, s.circles, s.polygons));
    s.name = "Rasterization / circle and polygon";
    s.description = "Grid-only test: cells touched by the circle or tiny polygon are occupied, even if the cell center is outside the shape.";
    result.push_back(s);
    s.circles.clear();
    s.polygons.clear();
    s.boxes = {box};
    s.grid = checked(buildOccupancyGrid(geometry, s.boundary, {}, {}, s.boxes));
    s.name = "Rasterization / rotated box";
    s.description = "Grid-only test: the 2 m by 0.3 m box is rotated 90 degrees. Compare physical shape with occupied cells.";
    result.push_back(s);
    s.boxes.clear();
    const auto corridor = closeCorridor(left, right);
    if (!corridor.success) throw std::runtime_error(corridor.reason);
    s.boundary = corridor.polygon;
    s.grid = checked(buildOccupancyGrid(geometry, s.boundary));
    s.name = "Rasterization / lane corridor";
    s.description = "Grid-only test: ordered left and right boundaries are joined by straight end caps. Outside is unknown.";
    result.push_back(s);
    for (const auto& fixture : staticScenarios()) {
        s = Scene{};
        s.name = fixture.name;
        s.description = fixture.description;
        s.start = fixture.start;
        s.goal = fixture.goal;
        s.config = fixture.config;
        s.expected_local_arrival = fixture.expected_success;
        // The local planner currently stops at the first wide wall.
        if (s.name == "Static / staggered wide walls") s.expected_local_arrival = false;
        s.boundary = fixture.boundary;
        if (!fixture.left.empty()) {
            const auto lane = closeCorridor(fixture.left, fixture.right);
            if (!lane.success) throw std::runtime_error(lane.reason);
            s.boundary = lane.polygon;
        }
        s.circles = fixture.circles;
        s.polygons = fixture.polygons;
        s.boxes = fixture.boxes;
        s.grid = checked(buildOccupancyGrid(fixture.geometry, s.boundary,
                                           s.circles, s.polygons, s.boxes));
        result.push_back(std::move(s));
    }
    return result;
}

} // namespace prove::planning::scenarios
