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

class Search {
public:
    Search(const OccupancyGrid& grid, const PlannerOptions& options)
        : grid_(grid), options_(options) {}

    bool isFree(int x, int y) const { return grid_.cellClearance(x, y) >= options_.robotRadius; }

    /// Cost per metre: one in open space, up to four close to walls.
    double costAt(double clearance) const {
        if (!(options_.comfort > 0)) return 1;
        const double missing = 1 - (clearance - options_.robotRadius) / options_.comfort;
        return 1 + 3 * std::clamp(missing, 0.0, 1.0);
    }

    /// Cost of a straight line, or nothing if the robot does not fit along it.
    std::optional<double> lineCost(const Eigen::Vector2d& a, const Eigen::Vector2d& b) const {
        const double length = (b - a).norm();
        const int steps = std::max(1, static_cast<int>(std::ceil(length / (0.5 * grid_.cellSize()))));
        double sum = 0;
        for (int i = 0; i <= steps; ++i) {
            const double clearance = grid_.clearance(a + (b - a) * i / steps);
            if (clearance < options_.robotRadius) return std::nullopt;
            sum += costAt(clearance);
        }
        return length * sum / (steps + 1);
    }

    std::vector<Eigen::Vector2i> run(const Eigen::Vector2i& start, const Eigen::Vector2i& goal) const {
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

        best[id(start.x(), start.y())] = 0;
        open.emplace(estimate(start.x(), start.y()), id(start.x(), start.y()));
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

    /// The position can be slightly too close to a wall, because it is measured. Finds the nearest
    /// cell where the robot fits, without passing through a wall.
    Eigen::Vector2i nearestFree(const Eigen::Vector2d& position) const {
        const auto cell = grid_.cellAt(position);
        if (isFree(cell.x(), cell.y())) return cell;
        const int reach = static_cast<int>(std::ceil((options_.robotRadius + 0.2) / grid_.cellSize()));
        std::optional<Eigen::Vector2i> found;
        double nearest = std::numeric_limits<double>::infinity();
        for (int y = cell.y() - reach; y <= cell.y() + reach; ++y) {
            for (int x = cell.x() - reach; x <= cell.x() + reach; ++x) {
                const double distance = std::hypot(x - cell.x(), y - cell.y());
                if (distance >= nearest || distance > reach || !isFree(x, y)) continue;
                if (crossesWall(position, grid_.center(x, y))) continue;
                found = Eigen::Vector2i(x, y);
                nearest = distance;
            }
        }
        if (!found) throw Error("plan: the start is inside a wall or too close to one");
        return *found;
    }

private:
    bool crossesWall(const Eigen::Vector2d& a, const Eigen::Vector2d& b) const {
        const int steps =
            std::max(1, static_cast<int>(std::ceil((b - a).norm() / (0.25 * grid_.cellSize()))));
        for (int i = 0; i <= steps; ++i) {
            if (grid_.clearance(a + (b - a) * i / steps) <= 0) return true;
        }
        return false;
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
    grid.width_ = std::max(1, static_cast<int>(std::ceil(plan.width * plan.resolution / grid.cellSize_ - 1e-9)));
    grid.height_ = std::max(1, static_cast<int>(std::ceil(plan.height * plan.resolution / grid.cellSize_ - 1e-9)));
    const auto w = static_cast<std::size_t>(grid.width_);
    const auto h = static_cast<std::size_t>(grid.height_);

    // A border of walls makes the outside of the plan count as wall.
    std::vector<float> cells((w + 2) * (h + 2), kFar);
    for (std::size_t x = 0; x < w + 2; ++x) cells[x] = cells[(h + 1) * (w + 2) + x] = 0;
    for (std::size_t y = 0; y < h + 2; ++y) cells[y * (w + 2)] = cells[y * (w + 2) + w + 1] = 0;
    for (int y = 0; y < plan.height; ++y) {
        for (int x = 0; x < plan.width; ++x) {
            const auto pixel = plan.pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(plan.width) +
                                           static_cast<std::size_t>(x)];
            if (pixel >= wallBelow) continue;
            const auto cell = grid.cellAt(plan.worldFromPixel({double(x), double(y)}));
            const auto cx = static_cast<std::size_t>(std::clamp(cell.x(), 0, grid.width_ - 1));
            const auto cy = static_cast<std::size_t>(std::clamp(cell.y(), 0, grid.height_ - 1));
            cells[(cy + 1) * (w + 2) + cx + 1] = 0;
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
            // To the edge of the wall cell instead of its centre.
            const double cellsAway = std::sqrt(cells[(y + 1) * (w + 2) + x + 1]);
            grid.clearance_[y * w + x] =
                static_cast<float>(std::max(0.0, cellsAway - 0.5) * grid.cellSize_);
        }
    }
    return grid;
}

double OccupancyGrid::cellClearance(int x, int y) const {
    if (x < 0 || y < 0 || x >= width_ || y >= height_) return 0;
    return clearance_[static_cast<std::size_t>(y) * static_cast<std::size_t>(width_) +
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
        !std::isfinite(options.comfort) || options.comfort < 0) {
        throw Error("plan: invalid robot size");
    }
    const Search search(grid, options);
    const auto goalCell = grid.cellAt(goal);
    if (!search.isFree(goalCell.x(), goalCell.y())) {
        throw Error("plan: the robot does not fit at the goal");
    }
    const auto startCell = search.nearestFree(start);
    const auto cells = search.run(startCell, goalCell);
    if (cells.empty()) throw Error("plan: there is no route wide enough for the robot");

    Route route;
    for (const auto& cell : cells) route.push_back(grid.center(cell.x(), cell.y()));
    route = straighten(search, route);
    // Cells stand for everything inside them, so the exact ends are as free as their cells.
    if (route.size() == 1) route.push_back(goal);
    else route.back() = goal;
    if (grid.cellAt(start) == startCell) route.front() = start;
    else route.insert(route.begin(), start);
    return route;
}

}  // namespace slam
