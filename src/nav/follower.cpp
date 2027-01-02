#include "slam/nav/follower.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

namespace slam {
namespace {

double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

/// The pose after driving `length` while turning evenly by `turn`.
Pose2d alongArc(const Pose2d& from, double length, double turn) {
    // The chord is a little shorter than the arc.
    const double half = 0.5 * turn;
    const double chord = std::abs(half) < 1e-6 ? length : length * std::sin(half) / half;
    return {from.x + chord * std::cos(from.heading + half), from.y + chord * std::sin(from.heading + half),
            from.heading + turn};
}

}  // namespace

Pose2d robotFromCamera(const Pose2d& camera, const CameraMount& mount) {
    const double heading = wrap(camera.heading - mount.yaw);
    const double c = std::cos(heading), s = std::sin(heading);
    return {camera.x - c * mount.forward + s * mount.left,
            camera.y - s * mount.forward - c * mount.left, heading};
}

void FollowerOptions::validate() const {
    for (double value : {maxSpeed, maxTurnRate, acceleration, lookahead, maxCornerCut, goalTolerance,
                         maxDeviation, poseTimeout, motorDelay}) {
        if (!std::isfinite(value) || !(value > 0)) {
            throw Error("follower: all limits must be finite and positive");
        }
    }
}

const char* toString(FollowState state) {
    switch (state) {
        case FollowState::Driving: return "driving";
        case FollowState::Waiting: return "waiting";
        case FollowState::OffRoute: return "off route";
        case FollowState::Arrived: return "arrived";
        case FollowState::Stopped: return "stopped";
    }
    return "unknown";
}

PathFollower::PathFollower(Route route, FollowerOptions options, FreeSpace space)
    : route_(std::move(route)), options_(options), space_(std::move(space)) {
    options_.validate();
    if (space_.grid && (!std::isfinite(space_.robotRadius) || !(space_.robotRadius > 0))) {
        throw Error("follower: invalid robot radius");
    }
    if (route_.size() < 2) throw Error("follower: a route needs at least two points");
    distance_.push_back(0);
    for (std::size_t i = 0; i < route_.size(); ++i) {
        if (!route_[i].allFinite()) throw Error("follower: invalid route");
        if (i > 0) distance_.push_back(distance_.back() + (route_[i] - route_[i - 1]).norm());
    }
}

Eigen::Vector2d PathFollower::pointAt(double distance) const {
    if (distance >= distance_.back()) return route_.back();
    const auto next = std::upper_bound(distance_.begin(), distance_.end(), std::max(0.0, distance));
    const auto i = static_cast<std::size_t>(next - distance_.begin());
    const double length = distance_[i] - distance_[i - 1];
    const double part = (std::max(0.0, distance) - distance_[i - 1]) / length;
    return route_[i - 1] + part * (route_[i] - route_[i - 1]);
}

/// The farthest point within the lookahead for which the straight way there stays close to the route.
Eigen::Vector2d PathFollower::target(const Eigen::Vector2d& position) const {
    constexpr double kStep = 0.02;
    const Eigen::Vector2d base = pointAt(progress_);
    const double nearest = std::min(0.05, options_.lookahead);
    for (double ahead = options_.lookahead; ahead > nearest; ahead -= kStep) {
        // Measured from the route itself, as the robot may be beside it.
        const Eigen::Vector2d chord = pointAt(progress_ + ahead) - base;
        const double length = chord.norm();
        double cut = 0;
        for (double d = kStep; d < ahead; d += kStep) {
            const Eigen::Vector2d p = pointAt(progress_ + d) - base;
            const double along = length > 0 ? std::clamp(p.dot(chord) / length, 0.0, length) : 0.0;
            const Eigen::Vector2d foot = length > 0 ? Eigen::Vector2d(chord * (along / length))
                                                    : Eigen::Vector2d(0, 0);
            cut = std::max(cut, (p - foot).norm());
        }
        if (cut <= options_.maxCornerCut) return pointAt(progress_ + ahead);
    }
    const Eigen::Vector2d close = pointAt(progress_ + nearest);
    // Avoids steering wildly at a point that is practically reached.
    return (close - position).norm() > 0.02 ? close : pointAt(progress_ + nearest + 0.05);
}

/// Where the robot is now, if it did what it was told since its position was measured.
Pose2d PathFollower::predict(const Pose2d& robot, Timestamp poseTime, Timestamp now) const {
    Pose2d pose = robot;
    for (std::size_t i = 0; i < sent_.size(); ++i) {
        const Timestamp from = std::max(sent_[i].time, poseTime);
        const Timestamp to = i + 1 < sent_.size() ? sent_[i + 1].time : now;
        if (to <= from) continue;
        const double dt = toSeconds(to - from);
        pose = alongArc(pose, sent_[i].command.linear * dt, sent_[i].command.angular * dt);
    }
    return pose;
}

/// How far the robot can drive along an arc, at most `length`, before it would touch a wall.
double PathFollower::freeLength(const Pose2d& robot, double curvature, double length) const {
    if (!space_.grid || !(length > 0)) return length;
    const auto& grid = *space_.grid;
    // The measured position can be a little too close already; then it must not get worse.
    const double needed = std::min(space_.robotRadius, grid.clearance({robot.x, robot.y}));
    const int steps = std::max(1, static_cast<int>(std::ceil(length / (0.5 * grid.cellSize()))));
    for (int i = 1; i <= steps; ++i) {
        const double s = length * i / steps;
        const auto pose = alongArc(robot, s, curvature * s);
        const double clearance = grid.clearance({pose.x, pose.y});
        if (clearance <= 0 || clearance < needed) return length * (i - 1) / steps;
    }
    return length;
}

void PathFollower::stop() {
    if (state_ != FollowState::Arrived) state_ = FollowState::Stopped;
    speed_ = 0;
}

VelocityCommand PathFollower::halt(FollowState state) {
    if (state != FollowState::Driving) blockedSince_.reset();
    state_ = state;
    speed_ = 0;
    turning_ = false;
    return {};
}

VelocityCommand PathFollower::update(Timestamp now, const std::optional<Pose2d>& robot,
                                     Timestamp poseTime, double hold, double motorDelay) {
    if (!std::isfinite(hold) || !(hold > 0) || !std::isfinite(motorDelay)) {
        throw Error("follower: invalid hold time or motor delay");
    }
    const double delay = std::max(options_.motorDelay, motorDelay);
    const auto command = steer(now, robot, poseTime, hold, delay);
    // Keep the command that may have been active when the oldest usable position was measured.
    while (sent_.size() > 1 && toSeconds(now - sent_[1].time) > options_.poseTimeout + delay) {
        sent_.pop_front();
    }
    sent_.push_back({now, command});
    return command;
}

VelocityCommand PathFollower::steer(Timestamp now, const std::optional<Pose2d>& robot,
                                    Timestamp poseTime, double hold, double delay) {
    const double dt = lastUpdate_ ? std::clamp(toSeconds(now - *lastUpdate_), 0.0, 0.2) : 0.0;
    lastUpdate_ = now;
    if (state_ != FollowState::Driving && state_ != FollowState::Waiting) return halt(state_);
    if (!robot || !std::isfinite(robot->x) || !std::isfinite(robot->y) ||
        !std::isfinite(robot->heading) || toSeconds(now - poseTime) > options_.poseTimeout) {
        return halt(FollowState::Waiting);
    }
    state_ = FollowState::Driving;

    const Eigen::Vector2d position(robot->x, robot->y);
    const double distanceToGoal = (route_.back() - position).norm();

    // Look for the nearest point only a bit ahead, as the route may pass the same place twice.
    constexpr double kStep = 0.02;
    const double end = std::min(distance_.back(), progress_ + 2 * options_.lookahead + 0.5);
    double deviation = (pointAt(progress_) - position).norm();
    for (double d = progress_ + kStep; d < end + kStep; d += kStep) {
        const double candidate = (pointAt(std::min(d, end)) - position).norm();
        if (candidate < deviation) {
            deviation = candidate;
            progress_ = std::min(d, end);
        }
    }
    if (deviation > options_.maxDeviation) return halt(FollowState::OffRoute);
    const double remaining = distance_.back() - progress_;
    if (distanceToGoal < options_.goalTolerance && remaining < 2 * options_.goalTolerance) {
        return halt(FollowState::Arrived);
    }

    const Eigen::Vector2d toTarget = target(position) - position;
    const double angle = wrap(std::atan2(toTarget.y(), toTarget.x()) - robot->heading);

    constexpr double kStartTurning = 1.0, kEndTurning = 0.3;  // radians
    turning_ = std::abs(angle) > (turning_ ? kEndTurning : kStartTurning);
    const double reach = std::max(toTarget.norm(), 0.5 * options_.goalTolerance);
    const double curvature = 2 * std::sin(angle) / reach;
    if (!turning_) {
        const double arc = std::abs(angle) < 1e-6 ? reach : reach * angle / std::sin(angle);
        if (freeLength(*robot, curvature, arc) >= arc) {
            blockedSince_.reset();
        } else if (constexpr double kAligned = 0.05; std::abs(angle) > kAligned) {
            turning_ = true;  // straight ahead there is more room
        } else {
            // Wait a moment, as it can be an error of the measured position.
            constexpr double kPatience = 1.0;  // seconds
            if (!blockedSince_) blockedSince_ = now;
            if (toSeconds(now - *blockedSince_) > kPatience) return halt(FollowState::OffRoute);
            return halt(FollowState::Driving);
        }
    }
    if (turning_) {
        speed_ = 0;
        return {0, std::copysign(std::min(options_.maxTurnRate, 1.5 * std::abs(angle)), angle)};
    }

    double speed = options_.maxSpeed;
    if (std::abs(curvature) * speed > options_.maxTurnRate) {
        speed = options_.maxTurnRate / std::abs(curvature);
    }
    speed = std::min(speed, std::sqrt(2 * options_.acceleration * std::max(0.0, remaining)) +
                                0.1 * options_.maxSpeed);
    speed_ = std::min(speed, speed_ + options_.acceleration * dt);

    // The robot has moved since its position was measured, and will go on until the next command
    // takes effect. Commands may take effect at once or up to `delay` late: where the robot is then
    // differs, as it is the same as having started to follow them that much earlier.
    const double ahead = speed_ * (hold + delay);
    for (const double late : {0.0, 0.5 * delay, delay}) {
        const Pose2d then = predict(*robot, poseTime - static_cast<Timestamp>(late * 1e9), now);
        speed_ = std::min(speed_, freeLength(then, curvature, ahead) / (hold + delay));
    }
    return {speed_, std::clamp(speed_ * curvature, -options_.maxTurnRate, options_.maxTurnRate)};
}

DriveLoop::DriveLoop(IRobotDrive& drive, FollowerOptions options, double rate)
    : drive_(drive), options_(options), period_(0) {
    options_.validate();
    if (!std::isfinite(rate) || rate < 1 || rate > 1000) throw Error("drive loop: invalid rate");
    period_ = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / rate));
    thread_ = std::thread([this] { run(); });
}

DriveLoop::~DriveLoop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        quit_ = true;
    }
    wake_.notify_all();
    thread_.join();
}

Timestamp DriveLoop::now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

void DriveLoop::follow(Route route, FreeSpace space) {
    PathFollower follower(std::move(route), options_, std::move(space));
    std::lock_guard<std::mutex> lock(mutex_);
    if (follower_) follower.continueFrom(*follower_);
    follower_ = std::move(follower);
    ++changes_;
    wakeUp_ = true;
    wake_.notify_all();
}

void DriveLoop::setPose(const std::optional<Pose2d>& robot, Timestamp time) {
    std::lock_guard<std::mutex> lock(mutex_);
    pose_ = robot;
    poseTime_ = time;
    ++changes_;
    wakeUp_ = true;
    wake_.notify_all();
}

void DriveLoop::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (follower_) follower_->stop();
    }
    // A command that is being sent now finishes first; later ones see the stopped follower.
    std::lock_guard<std::mutex> driving(driveMutex_);
    try {
        drive_.stop();
    } catch (const std::exception& e) {
        throw Error(std::string("drive: ") + e.what());
    }
    // Only now the robot was told: until here it may have been moving.
    std::lock_guard<std::mutex> lock(mutex_);
    if (follower_) follower_->stopped(now());
}

FollowState DriveLoop::state() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!error_.empty()) throw Error("drive: " + error_);
    return follower_ ? follower_->state() : FollowState::Waiting;
}

FollowState DriveLoop::settledState() {
    {
        std::unique_lock<std::mutex> lock(mutex_);
        const auto change = changes_;
        acted_.wait_for(lock, std::chrono::seconds(1),
                        [&] { return actedOn_ >= change || !error_.empty(); });
    }
    return state();
}

void DriveLoop::run() {
    std::string error;
    std::chrono::nanoseconds longest(0);  // slowest call of the robot's code so far
    try {
        while (true) {
            FollowState state = FollowState::Waiting;
            std::uint64_t change = 0;
            std::chrono::nanoseconds sending(0);
            {
                std::lock_guard<std::mutex> driving(driveMutex_);
                VelocityCommand command;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    if (quit_) break;
                    wakeUp_ = false;
                    change = changes_;
                    if (follower_) {
                        using Seconds = std::chrono::duration<double>;
                        command = follower_->update(now(), pose_, poseTime_,
                                                    Seconds(std::max(period_, longest)).count(),
                                                    Seconds(longest).count());
                        state = follower_->state();
                    }
                }
                const auto start = std::chrono::steady_clock::now();
                if (state == FollowState::Driving) drive_.drive(command);
                else drive_.stop();
                sending = std::chrono::steady_clock::now() - start;
                if (state == FollowState::Driving) longest = std::max(longest, sending);
            }
            std::unique_lock<std::mutex> lock(mutex_);
            actedOn_ = change;
            acted_.notify_all();
            auto wait = std::max(std::chrono::nanoseconds(0), period_ - sending);
            if (state == FollowState::Driving) {
                // Do not keep moving after the position has become too old.
                const std::chrono::nanoseconds expiry(
                    poseTime_ + static_cast<std::int64_t>(options_.poseTimeout * 1e9) + 1'000'000 - now());
                wait = std::clamp(expiry, std::chrono::nanoseconds(0), wait);
            }
            wake_.wait_for(lock, wait, [this] { return quit_ || wakeUp_; });
        }
    } catch (const std::exception& e) {
        error = e.what();
    } catch (...) {
        error = "unknown error";
    }
    try {
        std::lock_guard<std::mutex> driving(driveMutex_);
        drive_.stop();
    } catch (...) {
        if (error.empty()) error = "could not stop the robot";
    }
    std::lock_guard<std::mutex> lock(mutex_);
    error_ = error;
    acted_.notify_all();
}

}  // namespace slam
