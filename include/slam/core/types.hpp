#pragma once

#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

namespace slam {

class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

/// Nanoseconds on any monotonic clock. Must increase from frame to frame.
using Timestamp = std::int64_t;

inline double toSeconds(Timestamp t) { return static_cast<double>(t) * 1e-9; }

/// Rigid transform T_map_camera (camera frame: x right, y down, z forward).
using Pose = Eigen::Isometry3d;

enum class PixelFormat { Gray8, Bgr8, Rgb8, Depth16 /* millimetres */ };

/// Non-owning view of an image. The memory must stay valid during the call it is passed to.
struct ImageView {
    const std::uint8_t* data = nullptr;
    int width = 0;
    int height = 0;
    std::size_t stride = 0;  ///< bytes per row
    PixelFormat format = PixelFormat::Gray8;

    bool empty() const { return data == nullptr; }
};

struct ImuSample {
    Timestamp time = 0;
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();  ///< m/s^2
    Eigen::Vector3d angularVelocity = Eigen::Vector3d::Zero();  ///< rad/s
};

struct Frame {
    Timestamp time = 0;
    ImageView image;
    ImageView depth;  ///< RGB-D modes only
    std::vector<ImuSample> imu;  ///< inertial modes: samples since the previous frame
};

enum class TrackingState { NotInitialized, Tracking, Lost };

struct TrackingResult {
    Timestamp time = 0;
    TrackingState state = TrackingState::NotInitialized;
    std::optional<Pose> pose;  ///< set only while Tracking
};

struct Keyframe {
    std::uint64_t id = 0;
    Timestamp time = 0;
    Pose pose = Pose::Identity();
};

/// Engine-neutral copy of the current map.
struct MapSnapshot {
    std::vector<Keyframe> keyframes;
    std::vector<Eigen::Vector3d> points;
};

}  // namespace slam
