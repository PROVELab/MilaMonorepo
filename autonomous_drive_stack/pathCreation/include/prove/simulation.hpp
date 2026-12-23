#pragma once

#include "prove/detections.hpp"

namespace prove::planning {

// Simulation-only assumption: the complete axis-aligned grid rectangle is
// drivable and visible, except for reported obstacles. The rectangle's perimeter
// and everything outside the map are blocked. No sensor visibility or road
// boundaries are inferred from the detections. The caller must configure grid
// extents in the same ground-aligned frame as the poses and detection headers.
// Each call rebuilds the assumed area from scratch; it does not track occlusion
// or remember obstacles omitted from later detection lists.
GridBuildResult buildAssumedDemoGrid(const GridGeometry& geometry,
                                     const DetectionHeader& snapshot_header,
                                     const DetectionBatch& detections,
                                     const DetectionTiming& timing);

} // namespace prove::planning
