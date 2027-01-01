#pragma once

#include "args.hpp"

#include <opencv2/core.hpp>

#include <filesystem>
#include <memory>

namespace slam::cli {

struct Captured {
    Timestamp time = 0;
    cv::Mat image;  ///< BGR or gray
    cv::Mat depth;  ///< 16 bit millimetres, empty without a depth sensor
};

/// Frames from a camera, a video file or a recorded dataset directory.
class Source {
public:
    virtual ~Source() = default;
    virtual bool next(Captured& frame) = 0;
    virtual bool live() const { return false; }
};

/// The clock that live cameras stamp their frames with.
Timestamp steadyNow();

/// Reads `--camera N`, `--video FILE` or `--dataset DIR`. Width, height and fps are requests
/// to the camera; zero keeps its default.
std::unique_ptr<Source> openSource(const Args& args, int width, int height, double fps,
                                   bool needDepth);

/// Writes a dataset in the TUM layout (rgb.txt + rgb/), readable with `--dataset`.
class DatasetWriter {
public:
    explicit DatasetWriter(const std::filesystem::path& dir);
    void write(const Captured& frame);
    std::size_t size() const { return count_; }

private:
    std::filesystem::path dir_;
    std::size_t count_ = 0;
};

}  // namespace slam::cli
