#include "prove/simulation.hpp"

namespace prove::planning {

GridBuildResult buildAssumedDemoGrid(const GridGeometry& geometry,
                                     const DetectionHeader& snapshot_header,
                                     const DetectionBatch& detections,
                                     const DetectionTiming& timing) {
    const double end_x = geometry.origin_x + geometry.width * geometry.resolution;
    const double end_y = geometry.origin_y + geometry.height * geometry.resolution;
    const Polygon assumed_area{{geometry.origin_x, geometry.origin_y},
                               {end_x, geometry.origin_y},
                               {end_x, end_y},
                               {geometry.origin_x, end_y},
                               {geometry.origin_x, geometry.origin_y}};
    const auto base = buildOccupancyGrid(geometry, assumed_area);
    if (!base.success) return base;
    return overlayDetections3D(base.grid, snapshot_header, detections, timing);
}
} // namespace prove::planning
