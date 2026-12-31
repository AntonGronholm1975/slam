#pragma once

#include <filesystem>
#include <string>
#include <vector>

namespace slam {

struct CameraModel {
    enum class Type { Pinhole, Fisheye };

    Type type = Type::Pinhole;
    int width = 0;
    int height = 0;
    double fps = 30.0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    /// Pinhole: k1 k2 p1 p2 [k3] (OpenCV order). Fisheye: k1 k2 k3 k4.
    std::vector<double> distortion;

    /// Throws slam::Error if the values cannot describe a camera.
    void validate() const;

    std::string toJson() const;
    static CameraModel fromJson(const std::string& text);
    static CameraModel load(const std::filesystem::path& file);
    void save(const std::filesystem::path& file) const;
};

}  // namespace slam
