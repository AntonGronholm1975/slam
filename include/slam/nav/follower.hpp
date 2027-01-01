#pragma once

#include "slam/nav/planner.hpp"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace slam {

struct VelocityCommand {
    double linear = 0;  ///< m/s, forward
    double angular = 0;  ///< rad/s, counter-clockwise
};

/// Implement this for your robot.
class IRobotDrive {
public:
    virtual ~IRobotDrive() = default;
    /// Called many times per second. The robot must stop by itself when the calls cease.
    virtual void drive(const VelocityCommand& command) = 0;
    /// Must stop the robot at once. May be called repeatedly.
    virtual void stop() = 0;
};

/// Where the camera sits on the robot, seen from the point around which the robot turns.
struct CameraMount {
    double forward = 0;  ///< metres
    double left = 0;  ///< metres
    double yaw = 0;  ///< radians counter-clockwise from straight ahead
};

Pose2d robotFromCamera(const Pose2d& camera, const CameraMount& mount);

struct FollowerOptions {
    double maxSpeed = 0.15;  ///< m/s
    double maxTurnRate = 0.6;  ///< rad/s
    double acceleration = 0.3;  ///< m/s^2
    double lookahead = 0.3;  ///< metres; larger is smoother but cuts corners
    double goalTolerance = 0.1;  ///< metres
    double maxDeviation = 0.4;  ///< metres from the route before stopping
    double poseTimeout = 0.5;  ///< seconds without a new position before stopping

    void validate() const;
};

enum class FollowState {
    Driving,
    Waiting,  ///< stopped until the position is known again
    OffRoute,  ///< stopped for good; plan a new route
    Arrived,
    Stopped  ///< by stop()
};

const char* toString(FollowState state);

/// Steers along a route (pure pursuit). Drives arcs, and turns on the spot only when facing
/// another way. Every state but Driving commands zero velocity.
class PathFollower {
public:
    PathFollower(Route route, FollowerOptions options);

    /// `robot` is the latest known position, measured at `poseTime`. Both times are from the same
    /// clock.
    VelocityCommand update(Timestamp now, const std::optional<Pose2d>& robot, Timestamp poseTime);
    void stop() { state_ = FollowState::Stopped; }
    FollowState state() const { return state_; }

private:
    Eigen::Vector2d pointAt(double distance) const;
    VelocityCommand halt(FollowState state);

    Route route_;
    std::vector<double> distance_;  ///< along the route, at each of its points
    FollowerOptions options_;
    FollowState state_ = FollowState::Waiting;
    double progress_ = 0;
    double speed_ = 0;
    bool turning_ = false;
    std::optional<Timestamp> lastUpdate_;
};

/// Sends commands to the robot at a steady rate from its own thread, so the robot also stops when
/// the camera or the SLAM engine hangs. Stops the robot when destroyed.
class DriveLoop {
public:
    DriveLoop(IRobotDrive& drive, FollowerOptions options, double rate = 20);
    ~DriveLoop();
    DriveLoop(const DriveLoop&) = delete;
    DriveLoop& operator=(const DriveLoop&) = delete;

    static Timestamp now();  ///< steady clock

    void follow(Route route);
    /// Call for every camera frame; nothing if the position is unknown.
    void setPose(const std::optional<Pose2d>& robot, Timestamp time);
    void stop();
    /// Throws slam::Error if the robot could not be commanded.
    FollowState state() const;

private:
    void run();

    IRobotDrive& drive_;
    FollowerOptions options_;
    std::chrono::nanoseconds period_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::optional<PathFollower> follower_;
    std::optional<Pose2d> pose_;
    Timestamp poseTime_ = 0;
    std::string error_;
    bool quit_ = false;
    std::thread thread_;
};

}  // namespace slam
