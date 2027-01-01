#include "slam/nav/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <queue>

namespace slam {
namespace {

constexpr float kFar = 1e12f;

/// Squared distance to the nearest zero, in one dimension (Felzenszwalb and Huttenlocher).
void distanceTransform(std::vector<float>& values) {
    const int n = static_cast<int>(values.size());
    std::vector<float> result(values.size());
    std::vector<int> parabola(values.size());
    std::vector<double> from(values.size() + 1);
    const auto value = [&](int i) { return static_cast<double>(values[static_cast<std::size_t>(i)]); };
    const auto index = [](int i) { return static_cast<std::size_t>(i); };
    int k = 0;
    parabola[0] = 0;
    from[0] = -std::numeric_limits<double>::infinity();
    from[1] = std::numeric_limits<double>::infinity();
    for (int q = 1; q < n; ++q) {
        double crossing = 0;
        while (true) {
            const int p = parabola[index(k)];
            crossing = ((value(q) + double(q) * q) - (value(p) + double(p) * p)) / (2.0 * (q - p));
            if (crossing > from[index(k)]) break;
            --k;
        }
        ++k;
        parabola[index(k)] = q;
        from[index(k)] = crossing;
        from[index(k + 1)] = std::numeric_limits<double>::infinity();
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (from[index(k + 1)] < q) ++k;
        const int p = parabola[index(k)];
        result[index(q)] = static_cast<float>(double(q - p) * (q - p) + value(p));
    }
    values = std::move(result);
}

/// Calls `visit(x, y, length)` for every cell that a line touches, with the length inside it, until
/// that returns false. A line through a corner touches all cells around it.
template <typename Visit>
bool visitCells(const OccupancyGrid& grid, const Eigen::Vector2d& from, const Eigen::Vector2d& to,
                Visit&& visit) {
    const Eigen::Vector2d a = from / grid.cellSize(), d = (to - from) / grid.cellSize();
    const double length = (to - from).norm();
    int cell[2] = {static_cast<int>(std::floor(a.x())), static_cast<int>(std::floor(a.y()))};
    int step[2];
    double next[2], delta[2];  // position along the line, 0 to 1, of the next cell border
    for (int i = 0; i < 2; ++i) {
        step[i] = d[i] > 0 ? 1 : -1;
        const double border = d[i] > 0 ? cell[i] + 1 : cell[i];
        next[i] = d[i] != 0 ? (border - a[i]) / d[i] : std::numeric_limits<double>::infinity();
        delta[i] = d[i] != 0 ? 1 / std::abs(d[i]) : std::numeric_limits<double>::infinity();
    }
    double at = 0;
    while (true) {
        const double leave = std::min({next[0], next[1], 1.0});
        if (!visit(cell[0], cell[1], std::max(0.0, leave - at) * length)) return false;
        if (leave >= 1) return true;
        at = leave;
        const bool x = next[0] <= leave + 1e-9, y = next[1] <= leave + 1e-9;
        if (x && y && (!visit(cell[0] + step[0], cell[1], 0) || !visit(cell[0], cell[1] + step[1], 0))) {
            return false;
        }
        if (x) cell[0] += step[0], next[0] += delta[0];
        if (y) cell[1] += step[1], next[1] += delta[1];
    }
}

class Search {
public:
    Search(const OccupancyGrid& grid, const PlannerOptions& options)
        : grid_(grid), options_(options) {}

    bool isFree(int x, int y) const { return grid_.cellClearance(x, y) >= required(); }

    /// Cost per metre: one in open space, up to four close to walls.
    double costAt(double clearance) const {
        if (!(options_.comfort > 0)) return 1;
        const double missing = 1 - (clearance - required()) / options_.comfort;
        return 1 + 3 * std::clamp(missing, 0.0, 1.0);
    }

    /// Cost of a straight line, or nothing if the robot does not fit along it.
    std::optional<double> lineCost(const Eigen::Vector2d& a, const Eigen::Vector2d& b) const {
        double cost = 0;
        const bool free = visitCells(grid_, a, b, [&](int x, int y, double length) {
            cost += length * costAt(grid_.cellClearance(x, y));
            return isFree(x, y);
        });
        if (!free) return std::nullopt;
        return cost;
    }

    struct Seed {
        Eigen::Vector2i cell;
        double cost;  ///< in cells
    };

    /// Cells from the best of the seeds to the goal, empty if there is no way.
    std::vector<Eigen::Vector2i> run(const std::vector<Seed>& seeds, const Eigen::Vector2i& goal) const {
        const auto count = static_cast<std::size_t>(grid_.width()) * static_cast<std::size_t>(grid_.height());
        const auto id = [&](int x, int y) {
            return static_cast<std::size_t>(y) * static_cast<std::size_t>(grid_.width()) +
                   static_cast<std::size_t>(x);
        };
        constexpr auto kNone = std::numeric_limits<std::size_t>::max();
        std::vector<double> best(count, std::numeric_limits<double>::infinity());
        std::vector<std::size_t> parent(count, kNone);
        using Entry = std::pair<double, std::size_t>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
        const auto estimate = [&](int x, int y) { return std::hypot(x - goal.x(), y - goal.y()); };

        for (const auto& [cell, cost] : seeds) {
            best[id(cell.x(), cell.y())] = cost;
            open.emplace(cost + estimate(cell.x(), cell.y()), id(cell.x(), cell.y()));
        }
        const auto goalId = id(goal.x(), goal.y());
        while (!open.empty()) {
            const auto [priority, current] = open.top();
            open.pop();
            if (current == goalId) break;
            const int x = static_cast<int>(current % static_cast<std::size_t>(grid_.width()));
            const int y = static_cast<int>(current / static_cast<std::size_t>(grid_.width()));
            if (priority > best[current] + estimate(x, y) + 1e-9) continue;  // outdated entry
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    if ((dx == 0 && dy == 0) || !isFree(x + dx, y + dy)) continue;
                    if (!isFree(x + dx, y) || !isFree(x, y + dy)) continue;  // no cutting corners
                    const auto next = id(x + dx, y + dy);
                    const double cost =
                        best[current] +
                        std::hypot(dx, dy) * costAt(grid_.cellClearance(x + dx, y + dy));
                    if (cost < best[next]) {
                        best[next] = cost;
                        parent[next] = current;
                        open.emplace(cost + estimate(x + dx, y + dy), next);
                    }
                }
            }
        }
        if (std::isinf(best[goalId])) return {};
        std::vector<Eigen::Vector2i> cells;
        for (auto i = goalId; i != kNone; i = parent[i]) {
            cells.emplace_back(static_cast<int>(i % static_cast<std::size_t>(grid_.width())),
                               static_cast<int>(i / static_cast<std::size_t>(grid_.width())));
        }
        std::reverse(cells.begin(), cells.end());
        return cells;
    }

    /// The start may lack the margin, because the robot does not follow routes exactly, but the robot
    /// must fit. Finds all nearby cells with the margin that can be reached without touching a wall:
    /// the nearest may be on the wrong side of a narrow door.
    std::vector<Seed> seeds(const Eigen::Vector2d& position) const {
        const auto cell = grid_.cellAt(position);
        if (isFree(cell.x(), cell.y())) return {{cell, 0}};
        if (!fits(cell.x(), cell.y())) {
            throw Error("plan: the robot is too close to a wall to start; move it away");
        }
        const int reach = static_cast<int>(std::ceil((required() + 0.2) / grid_.cellSize()));
        std::vector<Seed> found;
        for (int y = cell.y() - reach; y <= cell.y() + reach; ++y) {
            for (int x = cell.x() - reach; x <= cell.x() + reach; ++x) {
                const double distance = std::hypot(x - cell.x(), y - cell.y());
                if (distance > reach || !isFree(x, y) || !fitsAlong(position, grid_.center(x, y))) {
                    continue;
                }
                found.push_back({Eigen::Vector2i(x, y), distance * costAt(0)});
            }
        }
        if (found.empty()) throw Error("plan: there is no way out from the start");
        return found;
    }

private:
    double required() const { return options_.robotRadius + options_.margin; }

    bool fits(int x, int y) const { return grid_.cellClearance(x, y) >= options_.robotRadius; }

    bool fitsAlong(const Eigen::Vector2d& a, const Eigen::Vector2d& b) const {
        return visitCells(grid_, a, b, [&](int x, int y, double) { return fits(x, y); });
    }

    const OccupancyGrid& grid_;
    const PlannerOptions& options_;
};

/// Replaces detours along cells by straight lines, as long as these are not closer to walls.
Route straighten(const Search& search, const Route& route) {
    Route result{route.front()};
    std::size_t from = 0;
    while (from + 1 < route.size()) {
        std::size_t to = from + 1;
        double along = search.lineCost(route[from], route[to]).value_or(0);
        for (std::size_t next = to + 1; next < route.size(); ++next) {
            along += search.lineCost(route[next - 1], route[next]).value_or(0);
            const auto direct = search.lineCost(route[from], route[next]);
            if (!direct) break;
            if (*direct <= along * 1.001) to = next;
        }
        result.push_back(route[to]);
        from = to;
    }
    return result;
}

}  // namespace

OccupancyGrid OccupancyGrid::fromPlan(const FloorPlan& plan, double cellSize, int wallBelow) {
    plan.validate();
    if (!std::isfinite(cellSize) || !(cellSize > 0)) throw Error("grid: cell size must be positive");
    OccupancyGrid grid;
    grid.cellSize_ = std::max(cellSize, plan.resolution);
    // Cells that are partly outside the plan are left out, and so count as wall.
    grid.width_ = static_cast<int>(std::floor(plan.width * plan.resolution / grid.cellSize_ + 1e-9));
    grid.height_ = static_cast<int>(std::floor(plan.height * plan.resolution / grid.cellSize_ + 1e-9));
    if (grid.width_ < 1 || grid.height_ < 1) throw Error("grid: the floor plan is smaller than a cell");
    const auto w = static_cast<std::size_t>(grid.width_);
    const auto h = static_cast<std::size_t>(grid.height_);
    grid.wall_.assign(w * h, false);

    // A border of walls makes the outside of the plan count as wall.
    std::vector<bool> wall((w + 2) * (h + 2), false);
    for (std::size_t x = 0; x < w + 2; ++x) wall[x] = wall[(h + 1) * (w + 2) + x] = true;
    for (std::size_t y = 0; y < h + 2; ++y) wall[y * (w + 2)] = wall[y * (w + 2) + w + 1] = true;
    const double scale = plan.resolution / grid.cellSize_;  // cells per pixel, at most one
    const auto first = [&](int pixel) { return static_cast<int>(std::floor(pixel * scale + 1e-9)); };
    const auto last = [&](int pixel) { return static_cast<int>(std::ceil((pixel + 1) * scale - 1e-9)) - 1; };
    for (int row = 0; row < plan.height; ++row) {
        const int y = plan.height - 1 - row;
        for (int x = 0; x < plan.width; ++x) {
            const auto pixel = plan.pixels[static_cast<std::size_t>(row) * static_cast<std::size_t>(plan.width) +
                                           static_cast<std::size_t>(x)];
            if (pixel >= wallBelow) continue;
            for (int cy = first(y); cy <= std::min(last(y), grid.height_ - 1); ++cy) {
                for (int cx = first(x); cx <= std::min(last(x), grid.width_ - 1); ++cx) {
                    const auto ux = static_cast<std::size_t>(cx), uy = static_cast<std::size_t>(cy);
                    wall[(uy + 1) * (w + 2) + ux + 1] = true;
                    grid.wall_[uy * w + ux] = true;
                }
            }
        }
    }
    // The gap between two cells is one cell less in each direction than between their centres.
    // Growing the walls by one cell makes the distance between centres equal to that gap.
    std::vector<float> cells((w + 2) * (h + 2), kFar);
    for (std::size_t y = 0; y < h + 2; ++y) {
        for (std::size_t x = 0; x < w + 2; ++x) {
            if (!wall[y * (w + 2) + x]) continue;
            for (std::size_t ny = y > 0 ? y - 1 : 0; ny <= std::min(y + 1, h + 1); ++ny) {
                for (std::size_t nx = x > 0 ? x - 1 : 0; nx <= std::min(x + 1, w + 1); ++nx) {
                    cells[ny * (w + 2) + nx] = 0;
                }
            }
        }
    }

    std::vector<float> line(h + 2);
    for (std::size_t x = 0; x < w + 2; ++x) {
        for (std::size_t y = 0; y < h + 2; ++y) line[y] = cells[y * (w + 2) + x];
        distanceTransform(line);
        for (std::size_t y = 0; y < h + 2; ++y) cells[y * (w + 2) + x] = line[y];
    }
    line.resize(w + 2);
    for (std::size_t y = 0; y < h + 2; ++y) {
        const auto row = cells.begin() + static_cast<std::ptrdiff_t>(y * (w + 2));
        std::copy(row, row + static_cast<std::ptrdiff_t>(w + 2), line.begin());
        distanceTransform(line);
        std::copy(line.begin(), line.end(), row);
    }

    grid.clearance_.resize(w * h);
    for (std::size_t y = 0; y < h; ++y) {
        for (std::size_t x = 0; x < w; ++x) {
            grid.clearance_[y * w + x] =
                static_cast<float>(std::sqrt(cells[(y + 1) * (w + 2) + x + 1]) * grid.cellSize_);
        }
    }
    return grid;
}

double OccupancyGrid::cellClearance(int x, int y) const {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return 0;
    return clearance_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
                      static_cast<std::size_t>(x)];
}

bool OccupancyGrid::isWall(int x, int y) const {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return true;
    return wall_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
                 static_cast<std::size_t>(x)];
}

double OccupancyGrid::clearance(const Eigen::Vector2d& world) const {
    if (!world.allFinite()) return 0;
    const auto cell = cellAt(world);
    return cellClearance(cell.x(), cell.y());
}

Eigen::Vector2d OccupancyGrid::center(int x, int y) const {
    return {(x + 0.5) * cellSize_, (y + 0.5) * cellSize_};
}

Eigen::Vector2i OccupancyGrid::cellAt(const Eigen::Vector2d& world) const {
    const auto index = [&](double metres, int count) {
        return static_cast<int>(std::clamp(std::floor(metres / cellSize_), -1.0, double(count)));
    };
    return {index(world.x(), width_), index(world.y(), height_)};
}

Route planRoute(const OccupancyGrid& grid, const Eigen::Vector2d& start, const Eigen::Vector2d& goal,
                const PlannerOptions& options) {
    if (!start.allFinite() || !goal.allFinite()) throw Error("plan: invalid start or goal");
    if (!std::isfinite(options.robotRadius) || !(options.robotRadius > 0) ||
        !std::isfinite(options.comfort) || options.comfort < 0 ||
        !std::isfinite(options.margin) || options.margin < 0) {
        throw Error("plan: invalid robot size");
    }
    const Search search(grid, options);
    const auto goalCell = grid.cellAt(goal);
    if (!search.isFree(goalCell.x(), goalCell.y())) {
        throw Error("plan: the robot does not fit at the goal");
    }
    const auto cells = search.run(search.seeds(start), goalCell);
    if (cells.empty()) throw Error("plan: there is no route wide enough for the robot");

    const bool startIsFree = grid.cellAt(start) == cells.front();
    Route route;
    if (startIsFree) route.push_back(start);
    for (const auto& cell : cells) route.push_back(grid.center(cell.x(), cell.y()));
    route.push_back(goal);
    route = straighten(search, route);
    if (!startIsFree) route.insert(route.begin(), start);
    return route;
}

}  // namespace slam
