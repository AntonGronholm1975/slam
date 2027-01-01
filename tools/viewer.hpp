#pragma once

#include "args.hpp"

#include "slam/map/floorplan.hpp"
#include "slam/nav/follower.hpp"

#include <opencv2/core.hpp>

#include <memory>

namespace slam::cli {

/// Shows what a command does in the Rerun viewer, if asked to with --view, --view-connect URL or
/// --view-save FILE. Otherwise every function does nothing.
class Viewer {
public:
    /// With `required`, a viewer is opened even if none of the options is given.
    explicit Viewer(const Args& args, bool required = false);
    ~Viewer();
    Viewer(const Viewer&) = delete;
    Viewer& operator=(const Viewer&) = delete;

    bool enabled() const { return impl_ != nullptr; }

    /// Call before the first frame.
    void camera(const CameraModel& camera);
    void plan(const AlignedPlan& aligned);
    /// Where the camera sits, so that the plan shows the robot and not the camera.
    void mount(const CameraMount& mount);

    void frame(Timestamp time, const cv::Mat& image, const TrackingResult& result);
    /// True twice per second of frame time. Then pass a snapshot to map().
    bool wantsMap(Timestamp time);
    void map(const MapSnapshot& snapshot);
    void marks(const std::vector<Mark>& marks);
    void route(const Route& route);
    /// May be called from another thread than the other functions.
    void velocity(const VelocityCommand& command);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace slam::cli
