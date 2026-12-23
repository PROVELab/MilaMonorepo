#pragma once

#include "prove/planner.hpp"

namespace prove::planning::path_geometry {

struct Projection { double s; double distance; bool ambiguous; };

bool validPath(const std::vector<PathPoint>& path);
Projection project(const std::vector<PathPoint>& path, Pose pose);
Pose interpolate(const std::vector<PathPoint>& path, double s);

}  // namespace prove::planning::path_geometry
