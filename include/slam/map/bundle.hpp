#pragma once

#include "slam/core/engine.hpp"

#include <filesystem>
#include <string>
#include <vector>

namespace slam {

/// A named place, used to align the map with a floor plan.
struct Mark {
    std::string name;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();  ///< map frame
};

/// Everything in a map directory except the engine's own files (in `engine/`).
struct MapBundle {
    static constexpr int kFormatVersion = 1;

    std::string engine;
    std::string engineVersion;
    SensorMode mode = SensorMode::Monocular;
    CameraModel camera;
    bool metricScale = false;  ///< true if map units are metres
    std::vector<Mark> marks;
    MapSnapshot map;

    static std::filesystem::path engineDir(const std::filesystem::path& dir) { return dir / "engine"; }

    /// Writes a new bundle; an existing manifest is never overwritten. Save engine data only
    /// into a new directory, before calling this method.
    void save(const std::filesystem::path& dir) const;
    static MapBundle load(const std::filesystem::path& dir);
};

/// Remembers places while mapping. Marks are attached to nearby keyframes, so they follow the
/// corrections the engine makes later (bundle adjustment, loop closing).
class MarkRecorder {
public:
    void add(const std::string& name, const Pose& cameraPose, const MapSnapshot& now);
    /// Positions in the final map. Throws if a mark lost all its keyframes.
    /// Scale is estimated from surviving keyframe pairs, or assumed unchanged if unavailable.
    std::vector<Mark> resolve(const MapSnapshot& final) const;
    std::size_t size() const { return pending_.size(); }

private:
    struct Anchor {
        std::uint64_t keyframe;
        Eigen::Vector3d offset;  ///< mark position in the keyframe's camera frame
        Eigen::Vector3d position;  ///< keyframe position when the mark was recorded
    };
    struct Pending {
        std::string name;
        std::vector<Anchor> anchors;
    };
    std::vector<Pending> pending_;
};

}  // namespace slam
