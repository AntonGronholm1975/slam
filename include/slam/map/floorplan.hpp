#pragma once

#include "slam/map/bundle.hpp"

#include <Eigen/Core>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace slam {

/// Gray image of a floor: dark is wall, bright is free.
/// World frame: metres, x right, y up, origin at the bottom-left corner of the image.
struct FloorPlan {
    int width = 0;
    int height = 0;
    double resolution = 0;  ///< metres per pixel
    std::vector<std::uint8_t> pixels;  ///< row by row, top row first

    /// Throws slam::Error if size, resolution and pixels do not fit together.
    void validate() const;
    /// Pixel coordinates count from the top-left; whole numbers are pixel centres.
    Eigen::Vector2d worldFromPixel(const Eigen::Vector2d& pixel) const;
    Eigen::Vector2d pixelFromWorld(const Eigen::Vector2d& world) const;
};

/// Where a mark of the map is on the floor plan.
struct PlanPoint {
    std::string name;
    Eigen::Vector2d position = Eigen::Vector2d::Zero();  ///< world frame
};

struct Pose2d {
    double x = 0;
    double y = 0;
    double heading = 0;  ///< radians, counter-clockwise from the x axis
};

/// Similarity transform from the map frame to the world frame. World z points up and is zero at the
/// average camera height.
struct Alignment {
    double scale = 1;  ///< metres per map unit
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d translation = Eigen::Vector3d::Zero();
    std::vector<PlanPoint> points;  ///< what it was computed from

    /// Throws slam::Error if this is not a similarity transform.
    void validate() const;
    Eigen::Vector3d toWorld(const Eigen::Vector3d& mapPoint) const;
    /// Position and viewing direction of a camera, seen from above.
    Pose2d toWorld(const Pose& cameraPose) const;
};

/// Finds the alignment from at least two marks. The camera must have been mounted level, or have
/// driven a route on a flat floor that is not one straight line. Throws slam::Error if that is
/// impossible. With `metricScale` the map's own scale is kept.
Alignment alignToPlan(const MapSnapshot& map, const std::vector<Mark>& marks,
                      const std::vector<PlanPoint>& points, bool metricScale);

/// Distance in metres between each plan point and where the alignment puts its mark.
std::vector<double> alignmentErrors(const Alignment& alignment, const std::vector<Mark>& marks);

/// The floor plan attached to a map, in `floorplan/` of the map directory.
struct AlignedPlan {
    FloorPlan plan;
    Alignment alignment;

    /// Replaces the plan of an existing map.
    void save(const std::filesystem::path& mapDir) const;
    /// Empty if the map has no floor plan.
    static std::optional<AlignedPlan> load(const std::filesystem::path& mapDir);
};

}  // namespace slam
