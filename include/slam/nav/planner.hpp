#pragma once

#include "slam/map/floorplan.hpp"

#include <Eigen/Core>

#include <cstddef>
#include <vector>

namespace slam {

/// The floor divided into square cells, with the distance from each to the nearest wall.
/// Everything outside the floor plan counts as wall.
class OccupancyGrid {
public:
    /// Pixels darker than `wallBelow` are walls. Cells are at least one plan pixel wide.
    static OccupancyGrid fromPlan(const FloorPlan& plan, double cellSize = 0.05, int wallBelow = 128);

    int width() const { return width_; }
    int height() const { return height_; }
    double cellSize() const { return cellSize_; }

    /// Metres from a point to the nearest wall, correct to about one cell. Zero inside walls.
    double clearance(const Eigen::Vector2d& world) const;
    double cellClearance(int x, int y) const;
    bool isWall(int x, int y) const { return cellClearance(x, y) <= 0; }
    Eigen::Vector2d center(int x, int y) const;
    Eigen::Vector2i cellAt(const Eigen::Vector2d& world) const;

private:
    int width_ = 0;
    int height_ = 0;
    double cellSize_ = 0;
    std::vector<float> clearance_;  ///< row by row, bottom row first
};

using Route = std::vector<Eigen::Vector2d>;

struct PlannerOptions {
    double robotRadius = 0.15;  ///< from the robot's turning centre to its farthest corner
    /// Extra distance to walls that is preferred where there is room.
    double comfort = 0.25;
};

/// Finds a route in the world frame from `start` to `goal`. Walls on the floor plan are the only
/// obstacles it knows. Throws slam::Error if there is no route.
Route planRoute(const OccupancyGrid& grid, const Eigen::Vector2d& start, const Eigen::Vector2d& goal,
                const PlannerOptions& options = {});

}  // namespace slam
