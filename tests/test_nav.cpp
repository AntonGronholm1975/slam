#include "slam/nav/follower.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <random>
#include <thread>

namespace {

using Eigen::Vector2d;

/// 6 x 4 m, 2 cm per pixel: two rooms and a door of the given width at the top of the wall.
slam::FloorPlan twoRooms(double doorWidth) {
    slam::FloorPlan plan{300, 200, 0.02, std::vector<std::uint8_t>(300 * 200, 255)};
    for (int y = 0; y < plan.height; ++y) {
        for (int x = 0; x < plan.width; ++x) {
            const double down = y * plan.resolution;
            const bool door = down > 0.5 && down < 0.5 + doorWidth;
            const bool wall = x < 3 || y < 3 || x >= 297 || y >= 197 || (x >= 148 && x < 152 && !door);
            if (wall) plan.pixels[static_cast<std::size_t>(y * plan.width + x)] = 0;
        }
    }
    return plan;
}

const Vector2d kStart(1, 1), kGoal(5, 1);

double smallestClearance(const slam::OccupancyGrid& grid, const slam::Route& route) {
    double smallest = 1e9;
    for (std::size_t i = 1; i < route.size(); ++i) {
        for (int k = 0; k <= 200; ++k) {
            smallest = std::min(smallest,
                                grid.clearance(route[i - 1] + (route[i] - route[i - 1]) * k / 200));
        }
    }
    return smallest;
}

constexpr slam::Timestamp kTick = 50'000'000;

slam::FollowerOptions options() { return {}; }

class FakeDrive : public slam::IRobotDrive {
public:
    void drive(const slam::VelocityCommand& command) override {
        if (broken) throw std::runtime_error("cable");
        moving = command.linear != 0 || command.angular != 0;
        ++drives;
    }
    void stop() override {
        moving = false;
        ++stops;
    }
    std::atomic<bool> moving{false}, broken{false};
    std::atomic<int> drives{0}, stops{0};
};

template <typename Condition>
bool eventually(Condition condition) {
    for (int i = 0; i < 400; ++i) {
        if (condition()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

}  // namespace

TEST(Grid, ClearanceFollowsTheWorldFrame) {
    slam::FloorPlan plan{40, 20, 0.1, std::vector<std::uint8_t>(800, 255)};
    plan.pixels[19 * 40] = 0;  // bottom-left pixel
    const auto grid = slam::OccupancyGrid::fromPlan(plan, 0.1);
    EXPECT_EQ(grid.clearance({0.05, 0.05}), 0);
    EXPECT_GT(grid.clearance({0.05, 1.95}), 0);
    EXPECT_NEAR(grid.clearance({1.0, 1.0}), 1.0, 0.11);  // the edge of the plan is a wall
    EXPECT_EQ(grid.clearance({-1, 1}), 0);
}

TEST(Planner, GoesThroughTheDoorAndKeepsItsDistance) {
    const auto grid = slam::OccupancyGrid::fromPlan(twoRooms(0.9));
    slam::PlannerOptions planner;
    const auto route = slam::planRoute(grid, kStart, kGoal, planner);
    EXPECT_EQ(route.front(), kStart);
    EXPECT_EQ(route.back(), kGoal);
    EXPECT_GE(smallestClearance(grid, route), planner.robotRadius);
    EXPECT_LT(route.size(), 20u);
}

TEST(Planner, RejectsImpossibleRoutes) {
    const auto grid = slam::OccupancyGrid::fromPlan(twoRooms(0.25));
    EXPECT_THROW(slam::planRoute(grid, kStart, kGoal), slam::Error);  // door too narrow
    EXPECT_THROW(slam::planRoute(grid, kStart, {3, 1}), slam::Error);  // goal in the wall
    EXPECT_THROW(slam::planRoute(grid, {3, 1}, kGoal), slam::Error);  // start in the wall
    EXPECT_THROW(slam::planRoute(grid, kStart, {50, 1}), slam::Error);
}

TEST(Planner, LeavesAWallOnTheSideWhereTheRobotIs) {
    const auto grid = slam::OccupancyGrid::fromPlan(twoRooms(0.9));
    const auto route = slam::planRoute(grid, {2.9, 1}, {1, 3});
    EXPECT_LT(route.at(1).x(), 2.9);
}

TEST(Follower, SimulatedRobotReachesTheGoalWithoutTouchingWalls) {
    const auto grid = slam::OccupancyGrid::fromPlan(twoRooms(0.9));
    slam::PlannerOptions planner;
    std::mt19937 random(1);
    std::normal_distribution<double> noise(0, 1);
    for (double heading : {0.0, 2.0, -3.1}) {
        slam::PathFollower follower(slam::planRoute(grid, kStart, kGoal, planner), options());
        slam::Pose2d robot{kStart.x(), kStart.y(), heading};
        slam::Timestamp time = 0;
        slam::VelocityCommand command, previous;
        for (int i = 0; i < 4000 && follower.state() != slam::FollowState::Arrived; ++i) {
            time += kTick;
            const slam::Pose2d measured{robot.x + 0.02 * noise(random), robot.y + 0.02 * noise(random),
                                        robot.heading + 0.03 * noise(random)};
            previous = command;
            command = follower.update(time, measured, time);
            ASSERT_NE(follower.state(), slam::FollowState::OffRoute);
            ASSERT_LE(command.linear, options().maxSpeed);
            ASSERT_GE(command.linear, 0);
            ASSERT_LE(std::abs(command.angular), options().maxTurnRate);
            ASSERT_LE(command.linear - previous.linear, options().acceleration * 0.05 + 1e-9);
            robot.x += command.linear * std::cos(robot.heading) * 0.05;
            robot.y += command.linear * std::sin(robot.heading) * 0.05;
            robot.heading += command.angular * 0.05;
            ASSERT_GT(grid.clearance({robot.x, robot.y}), planner.robotRadius - 0.05);
        }
        EXPECT_EQ(follower.state(), slam::FollowState::Arrived) << heading;
        EXPECT_LT((Vector2d(robot.x, robot.y) - kGoal).norm(), 0.2);
    }
}

TEST(Follower, WaitsWithoutAPositionAndContinues) {
    slam::PathFollower follower({{0, 0}, {3, 0}}, options());
    const slam::Pose2d robot{0, 0, 0};
    follower.update(kTick, robot, kTick);
    EXPECT_GT(follower.update(2 * kTick, robot, 2 * kTick).linear, 0);
    EXPECT_EQ(follower.update(3 * kTick, std::nullopt, 3 * kTick).linear, 0);
    EXPECT_EQ(follower.state(), slam::FollowState::Waiting);
    EXPECT_EQ(follower.update(20 * kTick, robot, 3 * kTick).linear, 0);  // old position
    EXPECT_EQ(follower.state(), slam::FollowState::Waiting);
    const slam::Pose2d invalid{std::nan(""), 0, 0};
    EXPECT_EQ(follower.update(21 * kTick, invalid, 21 * kTick).linear, 0);
    EXPECT_GT(follower.update(22 * kTick, robot, 22 * kTick).linear, 0);
}

TEST(Follower, StaysStoppedAfterLeavingTheRouteOrStop) {
    slam::PathFollower lost({{0, 0}, {3, 0}}, options());
    lost.update(kTick, slam::Pose2d{0, 1, 0}, kTick);
    EXPECT_EQ(lost.state(), slam::FollowState::OffRoute);
    EXPECT_EQ(lost.update(2 * kTick, slam::Pose2d{0, 0, 0}, 2 * kTick).linear, 0);
    EXPECT_EQ(lost.state(), slam::FollowState::OffRoute);

    slam::PathFollower stopped({{0, 0}, {3, 0}}, options());
    stopped.update(kTick, slam::Pose2d{0, 0, 0}, kTick);
    stopped.stop();
    EXPECT_EQ(stopped.update(2 * kTick, slam::Pose2d{0, 0, 2}, 2 * kTick).angular, 0);
}

TEST(Follower, AcceptsRoutesWithRepeatedPoints) {
    slam::PathFollower follower({{0, 0}, {0, 0}, {1, 0}, {1, 0}}, options());
    follower.update(kTick, slam::Pose2d{0, 0, 0}, kTick);
    const auto command = follower.update(2 * kTick, slam::Pose2d{0, 0, 0}, 2 * kTick);
    EXPECT_GT(command.linear, 0);
    EXPECT_EQ(command.angular, 0);
}

TEST(CameraMount, GivesTheTurningCentre) {
    const slam::CameraMount mount{0.1, 0.05, 0.5};
    const double heading = 1.2;
    const slam::Pose2d camera{2 + 0.1 * std::cos(heading) - 0.05 * std::sin(heading),
                              3 + 0.1 * std::sin(heading) + 0.05 * std::cos(heading), heading + 0.5};
    const auto robot = slam::robotFromCamera(camera, mount);
    EXPECT_NEAR(robot.x, 2, 1e-12);
    EXPECT_NEAR(robot.y, 3, 1e-12);
    EXPECT_NEAR(robot.heading, heading, 1e-12);
}

TEST(DriveLoop, StopsWhenPositionsCease) {
    FakeDrive drive;
    slam::DriveLoop loop(drive, options(), 100);
    loop.follow({{0, 0}, {3, 0}});
    EXPECT_TRUE(eventually([&] {
        loop.setPose(slam::Pose2d{0, 0, 0}, slam::DriveLoop::now());
        return drive.moving.load();
    }));
    EXPECT_TRUE(eventually([&] { return !drive.moving; }));  // as if the camera hangs
    EXPECT_EQ(loop.state(), slam::FollowState::Waiting);
}

TEST(DriveLoop, StopsOnDestructionAndOnErrors) {
    FakeDrive drive;
    {
        slam::DriveLoop loop(drive, options(), 100);
        loop.follow({{0, 0}, {3, 0}});
        EXPECT_TRUE(eventually([&] {
            loop.setPose(slam::Pose2d{0, 0, 0}, slam::DriveLoop::now());
            return drive.moving.load();
        }));
    }
    EXPECT_FALSE(drive.moving);

    slam::DriveLoop loop(drive, options(), 100);
    loop.follow({{0, 0}, {3, 0}});
    loop.setPose(slam::Pose2d{0, 0, 0}, slam::DriveLoop::now());
    drive.broken = true;
    const int stops = drive.stops;
    EXPECT_TRUE(eventually([&] {
        try {
            loop.state();
            loop.setPose(slam::Pose2d{0, 0, 0}, slam::DriveLoop::now());
            return false;
        } catch (const slam::Error&) {
            return true;
        }
    }));
    EXPECT_GT(drive.stops, stops);
    EXPECT_FALSE(drive.moving);
}
