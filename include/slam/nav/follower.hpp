#pragma once

#include "slam/nav/planner.hpp"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace slam {

struct VelocityCommand {
    double linear = 0;  ///< m/s, forward
    double angular = 0;  ///< rad/s, counter-clockwise
};

/// Implement this for your robot. DriveLoop calls it from more than one thread, but never at the same
/// time. It must not call the DriveLoop.
class IRobotDrive {
public:
    virtual ~IRobotDrive() = default;
    /// Called many times per second. The robot must stop by itself when the calls cease. The motors
    /// must act on the command, and the call return, within FollowerOptions::motorDelay: walls are
    /// only checked for that. Commands, stops included, must take effect in the order given: never
    /// act on an older one after a newer one.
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
    double lookahead = 0.3;  ///< metres; larger is smoother
    double maxCornerCut = 0.03;  ///< metres; looks less far ahead where it would cut more
    double goalTolerance = 0.1;  ///< metres
    double maxDeviation = 0.4;  ///< metres from the route before stopping
    double poseTimeout = 0.5;  ///< seconds without a new position before stopping
    double motorDelay = 0.2;  ///< seconds at most until the motors act on a command

    void validate() const;
};

/// Where the robot may be. With a grid, the follower never drives a curve on which the robot would
/// touch a wall, as far as the measured position is right.
struct FreeSpace {
    std::shared_ptr<const OccupancyGrid> grid;
    double robotRadius = 0.15;
};

enum class FollowState {
    Driving,
    Waiting,  ///< stopped until the position is known again
    OffRoute,  ///< stopped for good, too far away or blocked by a wall; plan a new route
    Arrived,
    Stopped  ///< by stop()
};

const char* toString(FollowState state);

/// Steers along a route (pure pursuit). Drives arcs, and turns on the spot only when facing
/// another way or when an arc would touch a wall. Every state but Driving commands zero velocity.
class PathFollower {
public:
    PathFollower(Route route, FollowerOptions options, FreeSpace space = {});

    /// `robot` is the latest known position, measured at `poseTime`. Both times are from the same
    /// clock. The next command must follow after at most `hold` seconds, as the way is checked for
    /// walls only that far. Robots are expected to do what they were told, up to motorDelay late.
    /// Give a longer `motorDelay` if the robot was seen to be slower than that.
    VelocityCommand update(Timestamp now, const std::optional<Pose2d>& robot, Timestamp poseTime,
                           double hold = 0.05, double motorDelay = 0);
    /// Call before the first update if the robot may still be moving from commands of `previous`.
    void continueFrom(const PathFollower& previous) { sent_ = previous.sent_; }
    /// Ends the route. Every later command is zero.
    void stop();
    /// Call if the command from the latest update() reaches the robot's code noticeably later than
    /// its `now`: the delays are counted from then.
    void dispatched(Timestamp when) {
        if (!sent_.empty()) sent_.back().time = when;
    }
    /// Call when the robot has been told to stop by other means than a command from update().
    void stopped(Timestamp now) { sent_.push_back({now, {}}); }
    FollowState state() const { return state_; }

private:
    Eigen::Vector2d pointAt(double distance) const;
    Eigen::Vector2d target(const Eigen::Vector2d& position) const;
    double freeLength(const Pose2d& robot, double curvature, double length) const;
    bool staysClear(const Pose2d& robot, Timestamp poseTime, Timestamp now,
                    const VelocityCommand& next, double hold, double delay) const;
    VelocityCommand steer(Timestamp now, const std::optional<Pose2d>& robot, Timestamp poseTime,
                          double hold, double delay);
    VelocityCommand halt(FollowState state);

    Route route_;
    std::vector<double> distance_;  ///< along the route, at each of its points
    FollowerOptions options_;
    FollowState state_ = FollowState::Waiting;
    double progress_ = 0;
    double speed_ = 0;
    bool turning_ = false;
    FreeSpace space_;
    std::optional<Timestamp> blockedSince_;
    struct Sent {
        Timestamp time;
        VelocityCommand command;
    };
    std::deque<Sent> sent_;  ///< recent commands, oldest first
    std::optional<Timestamp> lastUpdate_;
};

/// Sends commands to the robot for every new position, and at a steady rate, from its own thread, so the robot also stops when
/// the camera or the SLAM engine hangs. Stops the robot when destroyed.
class DriveLoop {
public:
    DriveLoop(IRobotDrive& drive, FollowerOptions options, double rate = 20);
    ~DriveLoop();
    DriveLoop(const DriveLoop&) = delete;
    DriveLoop& operator=(const DriveLoop&) = delete;

    static Timestamp now();  ///< steady clock

    void follow(Route route, FreeSpace space = {});
    /// Call for every camera frame; nothing if the position is unknown. `time` is now() from when
    /// the image arrived, before it was processed.
    void setPose(const std::optional<Pose2d>& robot, Timestamp time);
    /// When this returns the robot has been told to stop, and no motion command follows until
    /// another route is given. Throws slam::Error if that failed.
    void stop();
    /// Throws slam::Error if the robot could not be commanded.
    FollowState state() const;
    /// Like state(), but first waits, for at most a second, until the latest position and route have
    /// been acted on.
    FollowState settledState();

private:
    void run();

    IRobotDrive& drive_;
    FollowerOptions options_;
    std::chrono::nanoseconds period_;
    std::mutex driveMutex_;  ///< held while the robot is commanded; locked before mutex_
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::optional<PathFollower> follower_;
    std::optional<Pose2d> pose_;
    Timestamp poseTime_ = 0;
    std::string error_;
    bool quit_ = false;
    bool wakeUp_ = false;
    std::condition_variable acted_;
    std::uint64_t changes_ = 0, actedOn_ = 0;
    std::thread thread_;
};

}  // namespace slam
