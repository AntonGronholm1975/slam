#include "commands.hpp"

#include "slam/nav/follower.hpp"

#include <nlohmann/json.hpp>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <csignal>
#include <iostream>
#include <memory>

namespace slam::cli {
namespace {

namespace fs = std::filesystem;

AlignedPlan requirePlan(const fs::path& dir) {
    auto aligned = AlignedPlan::load(dir);
    if (!aligned) throw Error("the map has no floor plan; attach one with `slam align`");
    return std::move(*aligned);
}

/// A place is the name of a mark, or X,Y in metres on the floor plan.
Eigen::Vector2d parsePlace(const std::string& text, const MapBundle& bundle,
                           const AlignedPlan& aligned) {
    for (const auto& mark : bundle.marks) {
        if (mark.name == text) return aligned.alignment.toWorld(mark.position).head<2>();
    }
    const auto comma = text.find(',');
    try {
        if (comma != std::string::npos) {
            std::size_t endX = 0, endY = 0;
            const auto y = text.substr(comma + 1);
            const Eigen::Vector2d place(std::stod(text, &endX), std::stod(y, &endY));
            if (endX == comma && endY == y.size() && place.allFinite()) return place;
        }
    } catch (const std::exception&) {
    }
    throw Error("'" + text + "' is neither a mark of the map nor X,Y in metres");
}

PlannerOptions plannerOptions(const Args& args) {
    PlannerOptions options;
    options.robotRadius = args.number("robot-radius", options.robotRadius);
    options.comfort = args.number("comfort", options.comfort);
    return options;
}

OccupancyGrid makeGrid(const Args& args, const FloorPlan& plan) {
    const double wallBelow = args.number("wall-below", 128);
    if (!(wallBelow >= 1 && wallBelow <= 255)) throw Error("--wall-below must be 1 to 255");
    // Fine cells waste little space beside walls; large buildings get coarser ones.
    const double area = plan.width * plan.resolution * plan.height * plan.resolution;
    const double cell = std::max(0.02, std::sqrt(area / 4e6));
    return OccupancyGrid::fromPlan(plan, cell, static_cast<int>(wallBelow));
}

nlohmann::json toJson(const Route& route) {
    auto points = nlohmann::json::array();
    for (const auto& point : route) points.push_back({point.x(), point.y()});
    return points;
}

void drawRoute(const FloorPlan& plan, const OccupancyGrid& grid, const PlannerOptions& options,
               const Route& route, const std::string& file) {
    cv::Mat image(plan.height, plan.width, CV_8UC3);
    for (int y = 0; y < plan.height; ++y) {
        for (int x = 0; x < plan.width; ++x) {
            const auto gray = plan.pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(plan.width) +
                                          static_cast<std::size_t>(x)];
            const double clearance = grid.clearance(plan.worldFromPixel({double(x), double(y)}));
            cv::Vec3b colour(gray, gray, gray);
            const auto cell = grid.cellAt(plan.worldFromPixel({double(x), double(y)}));
            if (grid.isWall(cell.x(), cell.y())) colour = {60, 60, 200};
            else if (clearance < options.robotRadius + options.margin) colour = {190, 190, 255};
            image.at<cv::Vec3b>(y, x) = colour;
        }
    }
    const auto pixel = [&](const Eigen::Vector2d& world) {
        const Eigen::Vector2d p = plan.pixelFromWorld(world);
        return cv::Point(cvRound(p.x()), cvRound(p.y()));
    };
    const int size = std::max(1, std::max(plan.width, plan.height) / 300);
    for (std::size_t i = 1; i < route.size(); ++i) {
        cv::line(image, pixel(route[i - 1]), pixel(route[i]), {200, 80, 0}, size, cv::LINE_AA);
    }
    cv::circle(image, pixel(route.front()), 3 * size, {0, 160, 0}, cv::FILLED, cv::LINE_AA);
    cv::circle(image, pixel(route.back()), 3 * size, {0, 0, 200}, cv::FILLED, cv::LINE_AA);
    if (!cv::imwrite(file, image)) throw Error("cannot write " + file);
}

/// Prints one JSON line per command, for the program that controls the motors.
class JsonDrive final : public IRobotDrive {
public:
    JsonDrive(std::ostream& out, Viewer& viewer) : out_(out), viewer_(viewer) {}
    void drive(const VelocityCommand& command) override { write(command); }
    void stop() override { write({}); }

private:
    void write(const VelocityCommand& command) {
        out_ << nlohmann::json{{"linear", command.linear}, {"angular", command.angular}}.dump()
             << std::endl;
        if (!out_) throw Error("the program reading the commands is gone");
        viewer_.velocity(command);
    }
    std::ostream& out_;
    Viewer& viewer_;
};

}  // namespace

int plan(const Args& args, std::ostream& out) {
    const fs::path dir = args.require("map");
    const auto bundle = MapBundle::load(dir);
    const auto aligned = requirePlan(dir);
    const auto options = plannerOptions(args);
    const auto grid = makeGrid(args, aligned.plan);
    const auto from = parsePlace(args.require("from"), bundle, aligned);
    const auto to = parsePlace(args.require("to"), bundle, aligned);
    const auto overlay = args.get("overlay");
    args.rejectUnknown();

    const auto route = planRoute(grid, from, to, options);
    double length = 0;
    for (std::size_t i = 1; i < route.size(); ++i) length += (route[i] - route[i - 1]).norm();
    if (!overlay.empty()) drawRoute(aligned.plan, grid, options, route, overlay);
    out << nlohmann::json{{"length", length}, {"route", toJson(route)}}.dump() << std::endl;
    return 0;
}

int navigate(const Args& args, std::ostream& out) {
    const fs::path dir = args.require("map");
    const auto bundle = MapBundle::load(dir);
    const auto aligned = requirePlan(dir);
    const auto planner = plannerOptions(args);
    const auto grid = std::make_shared<const OccupancyGrid>(makeGrid(args, aligned.plan));
    const auto goal = parsePlace(args.require("to"), bundle, aligned);

    FollowerOptions follower;
    follower.maxSpeed = args.number("max-speed", follower.maxSpeed);
    follower.maxTurnRate = args.number("max-turn-rate", follower.maxTurnRate);
    follower.lookahead = args.number("lookahead", follower.lookahead);
    follower.goalTolerance = args.number("goal-tolerance", follower.goalTolerance);
    follower.motorDelay = args.number("motor-delay", follower.motorDelay);
    follower.validate();
    CameraMount mount;
    mount.forward = args.number("camera-forward", 0);
    mount.left = args.number("camera-left", 0);
    mount.yaw = args.number("camera-yaw", 0) * CV_PI / 180;

    std::cerr << "WARNING: the robot only knows the walls on the floor plan. It does not see people, "
                 "furniture or stairs. Stay close and be ready to switch it off."
              << std::endl;

    std::signal(SIGPIPE, SIG_IGN);  // JsonDrive reports it
    Viewer viewer(args);
    viewer.mount(mount);
    JsonDrive drive(out, viewer);
    DriveLoop loop(drive, follower);
    constexpr int kMaxRoutes = 10;
    int routes = 0;
    FollowState shown = FollowState::Stopped;
    followCamera(args, dir, bundle, viewer, [&](const TrackingResult& result, Timestamp received) {
        std::optional<Pose2d> robot;
        if (result.pose) robot = robotFromCamera(aligned.alignment.toWorld(*result.pose), mount);
        loop.setPose(robot, received);

        auto state = loop.settledState();
        if (robot && (routes == 0 || state == FollowState::OffRoute)) {
            if (routes == kMaxRoutes) throw Error("left the route too often; giving up");
            auto route = planRoute(*grid, {robot->x, robot->y}, goal, planner);
            std::cerr << (routes ? "left the route, new one: " : "route: ") << toJson(route).dump()
                      << std::endl;
            viewer.route(route);
            loop.follow(std::move(route), {grid, planner.robotRadius});
            ++routes;
            state = loop.settledState();
        } else if (state != shown) {
            std::cerr << toString(state) << std::endl;
            shown = state;
        }
        return state != FollowState::Arrived;
    }, [&] { loop.stop(); });
    const bool arrived = loop.state() == FollowState::Arrived;
    std::cerr << (arrived ? "arrived" : "ended before reaching the goal") << std::endl;
    return arrived ? 0 : 2;
}

}  // namespace slam::cli
