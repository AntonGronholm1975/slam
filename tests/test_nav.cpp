#include "slam/nav/follower.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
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
        std::this_thread::sleep_for(std::chrono::milliseconds(delay.load()));
    }
    void stop() override {
        moving = false;
        ++stops;
    }
    std::atomic<bool> moving{false}, broken{false};
    std::atomic<int> drives{0}, stops{0}, delay{0};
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
    EXPECT_TRUE(grid.isWall(0, 0));
    EXPECT_FALSE(grid.isWall(0, 19));
    EXPECT_LE(grid.clearance({1.0, 1.0}), 1.0);  // the edge of the plan is a wall
    EXPECT_GE(grid.clearance({1.0, 1.0}), 0.8);
    EXPECT_EQ(grid.clearance({-1, 1}), 0);
}

TEST(Planner, GoesThroughTheDoorAndKeepsItsDistance) {
    const auto grid = slam::OccupancyGrid::fromPlan(twoRooms(0.9));
    slam::PlannerOptions planner;
    const auto route = slam::planRoute(grid, kStart, kGoal, planner);
    EXPECT_EQ(route.front(), kStart);
    EXPECT_EQ(route.back(), kGoal);
    EXPECT_GE(smallestClearance(grid, route), planner.robotRadius + planner.margin);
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
    const auto grid = slam::OccupancyGrid::fromPlan(twoRooms(0.9), 0.02);
    const auto route = slam::planRoute(grid, {2.79, 1}, {1, 3});  // fits, but without the margin
    EXPECT_LT(route.at(1).x(), 2.79);
    EXPECT_GE(smallestClearance(grid, route), slam::PlannerOptions{}.robotRadius);
    EXPECT_THROW(slam::planRoute(grid, {2.9, 1}, {1, 3}), slam::Error);  // overlaps the wall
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
    const int stops = drive.stops;
    drive.broken = true;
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

TEST(Grid, ClearanceIsNeverTooLarge) {
    // Pixels and cells of different sizes, and a plan that is not a whole number of cells.
    slam::FloorPlan plan{53, 41, 0.04, std::vector<std::uint8_t>(53 * 41, 255)};
    std::mt19937 random(3);
    std::vector<Vector2d> corners;
    for (int i = 0; i < 12; ++i) {
        const int x = static_cast<int>(random() % 53), y = static_cast<int>(random() % 41);
        plan.pixels[static_cast<std::size_t>(y * 53 + x)] = 0;
        corners.emplace_back(x * 0.04, (40 - y) * 0.04);
    }
    const auto grid = slam::OccupancyGrid::fromPlan(plan, 0.05);
    std::uniform_real_distribution<double> anyX(-0.1, 2.3), anyY(-0.1, 1.8);
    for (int i = 0; i < 20000; ++i) {
        const Vector2d p(anyX(random), anyY(random));
        double real = std::min({p.x(), p.y(), 53 * 0.04 - p.x(), 41 * 0.04 - p.y()});
        for (const auto& corner : corners) {
            const double dx = std::max({corner.x() - p.x(), p.x() - corner.x() - 0.04, 0.0});
            const double dy = std::max({corner.y() - p.y(), p.y() - corner.y() - 0.04, 0.0});
            real = std::min(real, std::hypot(dx, dy));
        }
        ASSERT_LE(grid.clearance(p), std::max(real, 0.0) + 1e-6) << p.transpose();
    }
}

TEST(Follower, KeepsTheRobotRadiusAroundCorners) {
    // A wall fills the lower right quarter. The route turns around its corner.
    slam::FloorPlan plan{200, 200, 0.02, std::vector<std::uint8_t>(40000, 255)};
    for (int y = 100; y < 200; ++y) {
        for (int x = 100; x < 200; ++x) plan.pixels[static_cast<std::size_t>(y * 200 + x)] = 0;
    }
    const auto grid = slam::OccupancyGrid::fromPlan(plan, 0.02);
    slam::PlannerOptions planner;
    planner.comfort = 0;  // as close to the wall as allowed
    const auto planned = slam::planRoute(grid, {1.0, 0.4}, {3.4, 2.6}, planner);
    const double close = planner.robotRadius + planner.margin;
    const slam::Route sharp{{0.6, 2 + close}, {2 - close, 2 + close}, {2 - close, 0.6}};
    for (const auto& route : {planned, sharp}) {
        slam::PathFollower follower(route, options());
        const Vector2d along = route[1] - route[0];
        slam::Pose2d robot{route[0].x(), route[0].y(), std::atan2(along.y(), along.x())};
        slam::Timestamp time = 0;
        for (int i = 0; i < 4000 && follower.state() != slam::FollowState::Arrived; ++i) {
            time += kTick;
            const auto command = follower.update(time, robot, time);
            robot.x += command.linear * std::cos(robot.heading) * 0.05;
            robot.y += command.linear * std::sin(robot.heading) * 0.05;
            robot.heading += command.angular * 0.05;
            const double distance = std::hypot(std::max(2 - robot.x, 0.0), std::max(robot.y - 2, 0.0));
            ASSERT_GE(distance, planner.robotRadius) << robot.x << " " << robot.y;
        }
        EXPECT_EQ(follower.state(), slam::FollowState::Arrived);
    }
}

TEST(DriveLoop, NoCommandFollowsAStop) {
    FakeDrive drive;
    slam::DriveLoop loop(drive, options(), 1000);
    for (int i = 0; i < 100; ++i) {
        loop.follow({{0, 0}, {3, 0}});
        ASSERT_TRUE(eventually([&] {
            loop.setPose(slam::Pose2d{0, 0, 0}, slam::DriveLoop::now());
            return drive.moving.load();
        }));
        loop.stop();
        const int drives = drive.drives;
        ASSERT_FALSE(drive.moving);
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        ASSERT_EQ(drive.drives, drives);
    }
}

TEST(DriveLoop, StopsInTimeAtALowRate) {
    FakeDrive drive;
    slam::DriveLoop loop(drive, options(), 1);
    loop.setPose(slam::Pose2d{0, 0, 0}, slam::DriveLoop::now());
    loop.follow({{0, 0}, {0, 3}});  // turns at once
    slam::Timestamp last = 0;
    ASSERT_TRUE(eventually([&] {
        if (!drive.moving) loop.setPose(slam::Pose2d{0, 0, 0}, last = slam::DriveLoop::now());
        return drive.moving.load();
    }));
    ASSERT_TRUE(eventually([&] { return !drive.moving; }));
    EXPECT_LT(slam::toSeconds(slam::DriveLoop::now() - last), options().poseTimeout + 0.15);
}

TEST(Follower, TurnsInsteadOfDrivingIntoAWallBesideTheRoute) {
    const slam::FloorPlan plan{250, 100, 0.02, std::vector<std::uint8_t>(25000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    const double radius = 0.15;  // the wall is the edge of the plan, y = 0
    for (double heading : {-0.99, -0.8, -0.6, -0.4, -0.2, 0.9}) {
        slam::PathFollower follower({{1, 0.22}, {4, 0.22}}, options(), {grid, radius});
        slam::Pose2d robot{1, 0.22, heading};
        slam::Timestamp time = 0;
        for (int i = 0; i < 3000 && follower.state() != slam::FollowState::Arrived; ++i) {
            time += kTick;
            const auto command = follower.update(time, robot, time);
            robot.x += command.linear * std::cos(robot.heading) * 0.05;
            robot.y += command.linear * std::sin(robot.heading) * 0.05;
            robot.heading += command.angular * 0.05;
            ASSERT_GE(robot.y, radius - 1e-3) << heading;
        }
        EXPECT_EQ(follower.state(), slam::FollowState::Arrived) << heading;
    }
}

TEST(Follower, GivesUpInFrontOfAWall) {
    const slam::FloorPlan plan{100, 100, 0.02, std::vector<std::uint8_t>(10000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    slam::PathFollower follower({{1, 1}, {3, 1}}, options(), {grid, 0.15});  // leads out of the plan
    slam::Pose2d robot{1, 1, 0};
    for (slam::Timestamp time = kTick; time < 400 * kTick; time += kTick) {
        robot.x += follower.update(time, robot, time).linear * 0.05;
    }
    EXPECT_EQ(follower.state(), slam::FollowState::OffRoute);
    EXPECT_LE(robot.x, 2 - 0.15);
}

TEST(DriveLoop, ReactsToABadPositionAtALowRate) {
    for (const slam::Pose2d bad : {slam::Pose2d{1, 0, 0}, slam::Pose2d{std::nan(""), 0, 0}}) {
        FakeDrive drive;
        slam::DriveLoop loop(drive, options(), 1);
        loop.follow({{0, 0}, {0, 3}});  // turns at once
        loop.setPose(slam::Pose2d{0, 0, 0}, slam::DriveLoop::now());
        ASSERT_TRUE(eventually([&] { return drive.moving.load(); }));
        const auto start = slam::DriveLoop::now();
        loop.setPose(bad, start);
        ASSERT_TRUE(eventually([&] { return !drive.moving; }));
        EXPECT_LT(slam::toSeconds(slam::DriveLoop::now() - start), 0.2);
    }
}

TEST(DriveLoop, StopsWhenThePositionExpiresDuringASlowCommand) {
    FakeDrive drive;
    drive.delay = 50;
    slam::DriveLoop loop(drive, options(), 1);
    loop.follow({{0, 0}, {0, 3}});
    const auto now = slam::DriveLoop::now();
    loop.setPose(slam::Pose2d{0, 0, 0}, now - 470'000'000);
    ASSERT_TRUE(eventually([&] { return drive.drives > 0; }));
    ASSERT_TRUE(eventually([&] { return !drive.moving; }));
    EXPECT_LT(slam::toSeconds(slam::DriveLoop::now() - now), 0.25);
}

TEST(Planner, LeavesANarrowDoorOnTheSideOfTheGoal) {
    // The robot fits in the door, but without the margin. The other room is a little closer.
    const auto grid = slam::OccupancyGrid::fromPlan(twoRooms(0.36), 0.02);
    const double middle = 3.31;
    for (const double goal : {1.0, 5.0}) {
        const auto route = slam::planRoute(grid, {goal > 3 ? 2.97 : 3.03, middle}, {goal, 1});
        EXPECT_GE(smallestClearance(grid, route), slam::PlannerOptions{}.robotRadius);
    }
    EXPECT_THROW(slam::planRoute(grid, kStart, kGoal), slam::Error);
}

TEST(Follower, DoesNotReachAWallWhenPositionsCeaseOrCommandsAreRare) {
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    for (const double hold : {0.05, 0.25, 1.0}) {
        for (const double speed : {0.15, 1.2, 3.0}) {
            auto fast = options();
            fast.maxSpeed = speed;
            fast.acceleration = 100;
            slam::PathFollower follower({{2, 1}, {3.78, 1}}, fast, {grid, 0.15});
            double x = 2;
            slam::Timestamp time = 0;
            const auto tick = static_cast<slam::Timestamp>(hold * 1e9);
            // Positions arrive until the robot is close to the end, then no more.
            slam::Pose2d seen{x, 1, 0};
            slam::Timestamp seenAt = 0;
            for (int i = 0; i < 400; ++i) {
                time += tick;
                if (x < 3.6) {
                    seen.x = x;
                    seenAt = time;
                }
                x += follower.update(time, seen, seenAt, hold).linear * hold;
                ASSERT_LE(x, 4 - 0.15) << "hold " << hold << " speed " << speed;
            }
            EXPECT_GT(x, 3.4) << "hold " << hold << " speed " << speed;
        }
    }
}

TEST(DriveLoop, SettledStateIncludesTheLatestPosition) {
    FakeDrive drive;
    drive.delay = 20;
    for (int i = 0; i < 20; ++i) {
        slam::DriveLoop loop(drive, options(), 1);
        loop.setPose(slam::Pose2d{1, 0, 0}, slam::DriveLoop::now());
        loop.follow({{0.95, 0}, {1, 0}});
        EXPECT_EQ(loop.settledState(), slam::FollowState::Arrived);
    }
}

TEST(Follower, FindsASafeSpeedCloseToAWall) {
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 3;
    fast.acceleration = 100;
    slam::PathFollower follower({{3.5, 1}, {3.78, 1}}, fast, {grid, 0.15});
    slam::Pose2d robot{3.5, 1, 0};
    for (slam::Timestamp time = 1'000'000'000; time < 20'000'000'000; time += 1'000'000'000) {
        robot.x += follower.update(time, robot, time, 1.0).linear;
        ASSERT_LE(robot.x, 4 - 0.15);
    }
    EXPECT_EQ(follower.state(), slam::FollowState::Arrived);
}

TEST(Follower, DoesNotHitAWallInAFastCurveWithOldPositions) {
    // Drives exactly as told, in curves, with positions that are 0.45 s old.
    slam::FloorPlan plan{200, 200, 0.02, std::vector<std::uint8_t>(40000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 2;
    fast.maxTurnRate = 3;
    fast.acceleration = 100;
    fast.maxDeviation = 3;
    const slam::Route route{{0.4, 0.4}, {3.6, 0.4}, {3.6, 3.6}, {0.4, 3.6}, {0.4, 0.8}};
    slam::PathFollower follower(route, fast, {grid, 0.15});
    std::vector<slam::Pose2d> past{{0.4, 0.4, 0}};
    for (int i = 1; i < 2000; ++i) {
        const int seen = std::max(0, i - 9);
        const auto command = follower.update(i * kTick, past[static_cast<std::size_t>(std::min<int>(seen, i - 1))], seen * kTick);
        slam::Pose2d robot = past.back();
        for (int k = 0; k < 50; ++k) {  // fine steps instead of the follower's own formula
            robot.x += command.linear * std::cos(robot.heading) * 0.001;
            robot.y += command.linear * std::sin(robot.heading) * 0.001;
            robot.heading += command.angular * 0.001;
        }
        past.push_back(robot);
        ASSERT_GE(std::min({robot.x, robot.y, 4 - robot.x, 4 - robot.y}), 0.15 - 0.005) << i;
    }
}

TEST(DriveLoop, SlowRobotCodeIsTakenIntoAccount) {
    // A robot that drives until it is told otherwise, and takes long to accept a command.
    class SlowRobot : public slam::IRobotDrive {
    public:
        explicit SlowRobot(double x) : x_(x) {}
        void drive(const slam::VelocityCommand& command) override { set(command.linear), sleep(); }
        void stop() override { set(0); }
        double position() {
            std::lock_guard<std::mutex> lock(mutex_);
            return x_ + speed_ * slam::toSeconds(slam::DriveLoop::now() - since_);
        }

    private:
        void set(double speed) {
            std::lock_guard<std::mutex> lock(mutex_);
            const auto now = slam::DriveLoop::now();
            x_ += speed_ * slam::toSeconds(now - since_);
            speed_ = speed, since_ = now;
        }
        void sleep() { std::this_thread::sleep_for(std::chrono::milliseconds(200)); }
        std::mutex mutex_;
        double x_, speed_ = 0;
        slam::Timestamp since_ = slam::DriveLoop::now();
    };
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 2;
    fast.acceleration = 100;
    // How close it comes to the wall depends on where the long steps happen to end.
    for (const double start : {2.1, 2.2, 2.3, 2.4}) {
        SlowRobot robot(start);
        slam::DriveLoop loop(robot, fast);
        loop.follow({{start, 1}, {3.78, 1}}, {grid, 0.15});
        double farthest = 0;
        for (int i = 0; i < 1000 && loop.state() != slam::FollowState::Arrived; ++i) {
            const auto now = slam::DriveLoop::now();
            farthest = std::max(farthest, robot.position());
            loop.setPose(slam::Pose2d{robot.position(), 1, 0}, now);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        EXPECT_LE(farthest, 4 - 0.15) << start;
        EXPECT_GT(farthest, 3) << start;
    }
}

TEST(Follower, RememberedMotionEndsWithAStop) {
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 1;
    fast.acceleration = 100;
    slam::PathFollower first({{3.46, 1}, {3.78, 1}}, fast, {grid, 0.15});
    first.update(kTick, slam::Pose2d{3.46, 1, 0}, kTick);
    for (int i = 2; i < 6; ++i) first.update(i * kTick, slam::Pose2d{3.46, 1, 0}, i * kTick);
    first.stop();
    first.stopped(6 * kTick);
    slam::PathFollower second({{3.46, 1}, {3.78, 1}}, fast, {grid, 0.15});
    second.continueFrom(first);
    // Measured late enough after the stop that even slow motors have stopped.
    second.update(14 * kTick, slam::Pose2d{3.46, 1, 0}, 10 * kTick);
    EXPECT_GT(second.update(15 * kTick, slam::Pose2d{3.46, 1, 0}, 10 * kTick).linear, 0.9);
}

TEST(Follower, DoesNotHitAWallWhenTheMotorsAreLate) {
    // Curves as fast as the wheels are late, with positions that are 0.45 s old. Each command takes
    // effect after its own delay of up to 0.3 s.
    slam::FloorPlan plan{200, 200, 0.02, std::vector<std::uint8_t>(40000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 2;
    fast.maxTurnRate = 3;
    fast.acceleration = 100;
    fast.maxDeviation = 3;
    fast.motorDelay = 0.3;
    const slam::Route route{{0.4, 0.4}, {3.6, 0.4}, {3.6, 3.6}, {0.4, 3.6}, {0.4, 0.8}};
    std::mt19937 random(7);
    // The same delay for all, in ticks of 50 ms, or a new one for each command.
    for (const int fixed : {0, 2, 4, 6, -1, -2, -3, -4, -5, -6, -7, -8}) {
        slam::PathFollower follower(route, fast, {grid, 0.15});
        std::vector<slam::Pose2d> past{{0.4, 0.4, 0}};
        std::vector<slam::VelocityCommand> commands;
        std::vector<int> effective;
        slam::VelocityCommand acting;
        int latest = -1;
        for (int i = 1; i < 2000; ++i) {
            const int seen = std::min(std::max(0, i - 9), i - 1);
            commands.push_back(follower.update(i * kTick, past[static_cast<std::size_t>(seen)],
                                               std::max(0, i - 9) * kTick));
            effective.push_back(i + (fixed >= 0 ? fixed : static_cast<int>(random() % 7)));
            // A command that takes effect after a newer one already has is never obeyed.
            for (int c = static_cast<int>(commands.size()) - 1; c > latest; --c) {
                if (effective[static_cast<std::size_t>(c)] > i) continue;
                latest = c;
                acting = commands[static_cast<std::size_t>(c)];
            }
            slam::Pose2d robot = past.back();
            for (int k = 0; k < 50; ++k) {
                robot.x += acting.linear * std::cos(robot.heading) * 0.001;
                robot.y += acting.linear * std::sin(robot.heading) * 0.001;
                robot.heading += acting.angular * 0.001;
            }
            past.push_back(robot);
            ASSERT_GE(std::min({robot.x, robot.y, 4 - robot.x, 4 - robot.y}), 0.15 - 0.005)
                << "delay " << fixed << " at " << i;
        }
        EXPECT_EQ(follower.state(), slam::FollowState::Arrived) << "delay " << fixed;
    }
}

TEST(Follower, CountsDelaysFromWhenACommandWasDispatched) {
    // A stop that left late may still find the robot moving when the next position is measured.
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 1;
    fast.acceleration = 100;
    const slam::Pose2d robot{3.69, 1, 0};
    const auto speedAfterStop = [&](slam::Timestamp dispatched) {
        slam::PathFollower follower({{3, 1}, {3.835, 1}}, fast, {grid, 0.15});
        for (int i = 1; i < 10; ++i) follower.update(i * kTick, slam::Pose2d{3, 1, 0}, i * kTick);  // fast
        follower.update(10 * kTick, std::nullopt, 10 * kTick);  // position unknown: stop
        follower.dispatched(dispatched);
        return follower.update(15 * kTick, robot, 15 * kTick).linear;
    };
    EXPECT_LT(speedAfterStop(14 * kTick), 0.5 * speedAfterStop(10 * kTick));
}

TEST(DriveLoop, AllowsForRobotCodeThatIsSlowTheFirstTime) {
    class Robot : public slam::IRobotDrive {
    public:
        void drive(const slam::VelocityCommand& command) override {
            double none = 0;
            if (command.linear > 0) first.compare_exchange_strong(none, command.linear);
        }
        void stop() override {}
        std::atomic<double> first{0};
    } robot;
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 2;
    fast.acceleration = 100;
    fast.motorDelay = 0.5;  // the first call may take this long
    slam::DriveLoop loop(robot, fast);
    loop.follow({{3.55, 1}, {3.78, 1}}, {grid, 0.15});  // 0.3 m before the wall
    ASSERT_TRUE(eventually([&] {
        loop.setPose(slam::Pose2d{3.55, 1, 0}, slam::DriveLoop::now());
        return robot.first > 0;
    }));
    EXPECT_LT(robot.first, 0.45);  // 0.55 if only the period were allowed for
}

TEST(DriveLoop, RemembersTheSlowestCommand) {
    // Robot code that is slow once and fast otherwise.
    class Robot : public slam::IRobotDrive {
    public:
        void drive(const slam::VelocityCommand& command) override {
            if (command.linear > 0 && !slow.exchange(true)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(400));
            }
            speed = command.linear;
            ++drives;
        }
        void stop() override {}
        std::atomic<bool> slow{false};
        std::atomic<double> speed{0};
        std::atomic<int> drives{0};
    } robot;
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 2;
    fast.acceleration = 100;
    slam::DriveLoop loop(robot, fast);
    loop.follow({{3.55, 1}, {3.78, 1}}, {grid, 0.15});  // 0.3 m before the wall
    ASSERT_TRUE(eventually([&] {
        loop.setPose(slam::Pose2d{3.55, 1, 0}, slam::DriveLoop::now());
        return robot.slow && robot.drives > 10;
    }));
    EXPECT_LT(robot.speed, 0.5);  // 1.2 m/s if only the latest calls counted
}

TEST(DriveLoop, MotionDuringAStopIsRemembered) {
    class Robot : public slam::IRobotDrive {
    public:
        void drive(const slam::VelocityCommand& command) override {
            if (command.linear > 0) ++moving;
            speed = command.linear;
            ++drives;
            std::this_thread::sleep_for(std::chrono::milliseconds(400));
        }
        void stop() override {}
        std::atomic<int> moving{0}, drives{0};
        std::atomic<double> speed{0};
    } robot;
    const slam::FloorPlan plan{200, 100, 0.02, std::vector<std::uint8_t>(20000, 255)};
    const auto grid = std::make_shared<const slam::OccupancyGrid>(slam::OccupancyGrid::fromPlan(plan, 0.02));
    auto fast = options();
    fast.maxSpeed = 1;
    fast.acceleration = 100;
    fast.poseTimeout = 10;  // so that the position from before the stop stays in use
    slam::DriveLoop loop(robot, fast);
    const auto measured = slam::DriveLoop::now();
    loop.setPose(slam::Pose2d{3.35, 1, 0}, measured);  // 0.5 m before the wall
    const slam::Route route{{3.35, 1}, {3.8, 1}};
    loop.follow(route, {grid, 0.15});
    ASSERT_TRUE(eventually([&] { return robot.moving > 0; }));
    loop.stop();  // returns when the robot code has: until then it was driving
    const int before = robot.drives;
    loop.follow(route, {grid, 0.15});
    ASSERT_TRUE(eventually([&] { return robot.drives > before + 1; }));
    EXPECT_LT(robot.speed, 0.45);  // more if the new route forgot the motion before the stop
}
