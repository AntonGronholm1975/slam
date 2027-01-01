#include "viewer.hpp"

#ifdef SLAM_WITH_VIEWER

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <rerun.hpp>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <optional>

namespace slam::cli {
namespace {

rerun::Position3D position(const Eigen::Vector3d& p) {
    return {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())};
}

void check(const rerun::Error& error, const std::string& what) {
    if (error.is_err()) throw Error(what + ": " + error.description);
}

}  // namespace

struct Viewer::Impl {
    rerun::RecordingStream stream{"slam"};
    std::optional<CameraModel> model;
    cv::Mat undistortX, undistortY;
    std::optional<AlignedPlan> aligned;

    std::optional<Timestamp> first;
    std::optional<Timestamp> mapShown;
    std::atomic<double> seconds{0};  ///< of the latest frame

    std::vector<std::vector<rerun::Position3D>> trajectory;
    Timestamp trajectoryAdded = 0;
    Timestamp trajectoryShown = 0;
    std::optional<TrackingState> state;

    /// Where a point of the world frame is on the floor plan image.
    rerun::Position2D pixel(const Eigen::Vector2d& world) const {
        const Eigen::Vector2d p = aligned->plan.pixelFromWorld(world);
        // Whole numbers are pixel centres here, but pixel corners in the viewer.
        return {static_cast<float>(p.x() + 0.5), static_cast<float>(p.y() + 0.5)};
    }

    rerun::Position2D pixelOfMapPoint(const Eigen::Vector3d& point) const {
        return pixel(aligned->alignment.toWorld(point).head<2>());
    }

    float planSize() const {
        return static_cast<float>(std::max(aligned->plan.width, aligned->plan.height));
    }

    /// What is logged before the first frame, such as a saved map, belongs to every point in time.
    template <typename T>
    void log(const char* path, const T& data) const {
        if (first) stream.log(path, data);
        else stream.log_static(path, data);
    }
};

Viewer::Viewer(const Args& args, bool required) {
    const bool spawn = args.has("view");
    const auto url = args.get("view-connect");
    const auto file = args.get("view-save");
    const int chosen = spawn + args.has("view-connect") + args.has("view-save");
    if (chosen > 1) throw Error("give only one of --view, --view-connect and --view-save");
    if (chosen == 0 && !required) return;

    impl_ = std::make_unique<Impl>();
    auto& stream = impl_->stream;
    if (!file.empty()) {
        check(stream.save(file), "cannot write " + file);
    } else if (!url.empty()) {
        check(stream.connect_grpc(url), "cannot connect to " + url);
    } else {
        auto error = stream.spawn();
        const char* home = std::getenv("HOME");
        if (error.is_err() && home) {  // where scripts/install_viewer.sh puts it
            const std::string installed = std::string(home) + "/.local/bin/rerun";
            rerun::SpawnOptions options;
            options.executable_path = installed;
            error = stream.spawn(options);
        }
        check(error, "cannot start the viewer (run scripts/install_viewer.sh)");
    }
    stream.log_static("world", rerun::ViewCoordinates::RDF);  // as the camera: x right, y down
}

Viewer::~Viewer() = default;

void Viewer::camera(const CameraModel& camera) {
    if (!impl_) return;
    impl_->model = camera;
    const cv::Mat K = (cv::Mat_<double>(3, 3) << camera.fx, 0, camera.cx, 0, camera.fy, camera.cy,
                       0, 0, 1);
    const cv::Size size(camera.width, camera.height);
    // The viewer only knows cameras without distortion, so the images are undistorted for it.
    if (camera.type == CameraModel::Type::Fisheye) {
        cv::fisheye::initUndistortRectifyMap(K, cv::Mat(camera.distortion), cv::Mat::eye(3, 3, CV_64F),
                                             K, size, CV_16SC2, impl_->undistortX,
                                             impl_->undistortY);
    } else if (!camera.distortion.empty()) {
        cv::initUndistortRectifyMap(K, camera.distortion, cv::Mat(), K, size, CV_16SC2,
                                    impl_->undistortX, impl_->undistortY);
    }
    const std::array<float, 9> columns{static_cast<float>(camera.fx), 0, 0,
                                       0, static_cast<float>(camera.fy), 0,
                                       static_cast<float>(camera.cx),
                                       static_cast<float>(camera.cy), 1};
    impl_->stream.log_static(
        "world/camera/image",
        rerun::Pinhole(rerun::components::PinholeProjection(rerun::encodings::Mat3x3(columns)))
            .with_resolution(camera.width, camera.height)
            .with_image_plane_distance(0.2f));
}

void Viewer::plan(const AlignedPlan& aligned) {
    if (!impl_) return;
    impl_->aligned = aligned;
    const auto& plan = aligned.plan;
    impl_->stream.log_static(
        "plan/floor",
        rerun::Image::from_grayscale8(
            plan.pixels, {static_cast<std::uint32_t>(plan.width),
                          static_cast<std::uint32_t>(plan.height)}));
}

void Viewer::frame(Timestamp time, const cv::Mat& image, const TrackingResult& result) {
    if (!impl_) return;
    auto& stream = impl_->stream;
    if (!impl_->first) impl_->first = time;
    impl_->seconds = toSeconds(time - *impl_->first);
    stream.set_time_duration_secs("time", impl_->seconds);

    cv::Mat shown = image;
    if (!impl_->undistortX.empty() && image.size() == impl_->undistortX.size()) {
        cv::remap(image, shown, impl_->undistortX, impl_->undistortY, cv::INTER_LINEAR);
    }
    std::vector<std::uint8_t> jpeg;
    cv::imencode(".jpg", shown, jpeg, {cv::IMWRITE_JPEG_QUALITY, 75});
    stream.log("world/camera/image", rerun::EncodedImage::from_bytes(jpeg, "image/jpeg"));

    if (impl_->state != result.state) {
        impl_->state = result.state;
        const char* text = result.state == TrackingState::Tracking ? "tracking"
                           : result.state == TrackingState::Lost   ? "lost"
                                                                   : "initializing";
        stream.log("log", rerun::TextLog(text));
    }
    if (!result.pose) {
        // Start a new line afterwards, instead of bridging the gap.
        if (!impl_->trajectory.empty() && !impl_->trajectory.back().empty()) {
            impl_->trajectory.emplace_back();
        }
        if (impl_->aligned) stream.log("plan/robot", rerun::Clear::FLAT);
        return;
    }

    const Pose& pose = *result.pose;
    const Eigen::Matrix3f rotation = pose.linear().cast<float>();
    std::array<float, 9> columns{};
    Eigen::Map<Eigen::Matrix3f>(columns.data()) = rotation;  // both are column by column
    const auto at = position(pose.translation());
    stream.log("world/camera", rerun::Transform3D::from_translation_mat3x3(
                                   {at.x(), at.y(), at.z()},
                                   rerun::components::TransformMat3x3(
                                       rerun::encodings::Mat3x3(columns))));

    // Five points per second are enough, and keep the recording small.
    if (impl_->trajectory.empty()) impl_->trajectory.emplace_back();
    if (impl_->trajectory.back().empty() || time - impl_->trajectoryAdded >= 200'000'000) {
        impl_->trajectory.back().push_back(at);
        impl_->trajectoryAdded = time;
    }
    if (time - impl_->trajectoryShown >= 500'000'000) {
        std::vector<rerun::LineStrip3D> strips;
        for (const auto& part : impl_->trajectory) {
            if (part.size() > 1) strips.emplace_back(part);
        }
        stream.log("world/trajectory",
                   rerun::LineStrips3D(strips).with_colors({rerun::Color(255, 200, 0)}));
        impl_->trajectoryShown = time;
    }

    if (impl_->aligned) {
        const auto world = impl_->aligned->alignment.toWorld(pose);
        const Eigen::Vector2d here(world.x, world.y);
        const auto from = impl_->pixel(here);
        const auto to = impl_->pixel(
            here + 0.3 * Eigen::Vector2d(std::cos(world.heading), std::sin(world.heading)));
        stream.log("plan/robot",
                   rerun::Arrows2D::from_vectors({{to.x() - from.x(), to.y() - from.y()}})
                       .with_origins({from})
                       .with_radii({impl_->planSize() / 250})
                       .with_colors({rerun::Color(220, 0, 0)}));
    }
}

bool Viewer::wantsMap(Timestamp time) {
    if (!impl_) return false;
    if (impl_->mapShown && time - *impl_->mapShown < 500'000'000) return false;
    impl_->mapShown = time;
    return true;
}

void Viewer::map(const MapSnapshot& snapshot) {
    if (!impl_ || snapshot.keyframes.empty()) return;

    std::vector<rerun::Position3D> points;
    points.reserve(snapshot.points.size());
    for (const auto& point : snapshot.points) points.push_back(position(point));
    impl_->log("world/points", rerun::Points3D(points)
                                   .with_radii({rerun::Radius::ui_points(1.5f)})
                                   .with_colors({rerun::Color(180, 180, 180)}));

    std::vector<rerun::Position3D> keyframes;
    for (const auto& keyframe : snapshot.keyframes) {
        keyframes.push_back(position(keyframe.pose.translation()));
    }
    impl_->log("world/keyframes", rerun::Points3D(keyframes)
                                      .with_radii({rerun::Radius::ui_points(3.0f)})
                                      .with_colors({rerun::Color(0, 120, 255)}));

    if (impl_->aligned) {
        std::vector<rerun::Position2D> route;
        for (const auto& keyframe : snapshot.keyframes) {
            route.push_back(impl_->pixelOfMapPoint(keyframe.pose.translation()));
        }
        impl_->log("plan/keyframes", rerun::Points2D(route)
                                         .with_radii({impl_->planSize() / 300})
                                         .with_colors({rerun::Color(0, 120, 255)}));
    }
}

void Viewer::marks(const std::vector<Mark>& marks) {
    if (!impl_ || marks.empty()) return;
    std::vector<rerun::Position3D> points;
    std::vector<rerun::components::Text> names;
    for (const auto& mark : marks) {
        points.push_back(position(mark.position));
        names.emplace_back(mark.name);
    }
    impl_->log("world/marks", rerun::Points3D(points)
                                         .with_labels(names)
                                         .with_radii({rerun::Radius::ui_points(5.0f)})
                                         .with_colors({rerun::Color(0, 200, 80)}));
    if (impl_->aligned) {
        std::vector<rerun::Position2D> onPlan;
        for (const auto& mark : marks) onPlan.push_back(impl_->pixelOfMapPoint(mark.position));
        impl_->log("plan/marks", rerun::Points2D(onPlan)
                                            .with_labels(names)
                                            .with_radii({impl_->planSize() / 150})
                                            .with_colors({rerun::Color(0, 160, 60)}));
    }
}

void Viewer::route(const Route& route) {
    if (!impl_ || !impl_->aligned) return;
    std::vector<rerun::Position2D> points;
    for (const auto& point : route) points.push_back(impl_->pixel(point));
    impl_->stream.log("plan/route", rerun::LineStrips2D({rerun::LineStrip2D(points)})
                                        .with_radii({impl_->planSize() / 400})
                                        .with_colors({rerun::Color(255, 140, 0)}));
}

void Viewer::velocity(const VelocityCommand& command) {
    if (!impl_) return;
    impl_->stream.set_time_duration_secs("time", impl_->seconds);
    impl_->stream.log("drive/linear", rerun::Scalars(command.linear));
    impl_->stream.log("drive/angular", rerun::Scalars(command.angular));
}

}  // namespace slam::cli

#else  // built without the viewer

namespace slam::cli {

struct Viewer::Impl {};

Viewer::Viewer(const Args& args, bool required) {
    const int chosen = args.has("view") + args.has("view-connect") + args.has("view-save");
    if (chosen > 0 || required) {
        throw Error("this build has no viewer; configure with -DSLAM_BUILD_VIEWER=ON");
    }
}

Viewer::~Viewer() = default;
void Viewer::camera(const CameraModel&) {}
void Viewer::plan(const AlignedPlan&) {}
void Viewer::frame(Timestamp, const cv::Mat&, const TrackingResult&) {}
bool Viewer::wantsMap(Timestamp) { return false; }
void Viewer::map(const MapSnapshot&) {}
void Viewer::marks(const std::vector<Mark>&) {}
void Viewer::route(const Route&) {}
void Viewer::velocity(const VelocityCommand&) {}

}  // namespace slam::cli

#endif
