#include "source.hpp"
#include "video_timestamp.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

namespace slam::cli {

Timestamp steadyNow() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

namespace {

namespace fs = std::filesystem;

class CameraSource final : public Source {
public:
    CameraSource(int index, int width, int height, double fps) {
        if (!capture_.open(index, cv::CAP_V4L2) && !capture_.open(index)) {
            throw Error("cannot open camera " + std::to_string(index));
        }
        capture_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        if (width > 0) capture_.set(cv::CAP_PROP_FRAME_WIDTH, width);
        if (height > 0) capture_.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        if (fps > 0) capture_.set(cv::CAP_PROP_FPS, fps);
        capture_.set(cv::CAP_PROP_BUFFERSIZE, 1);  // stale frames are worse than dropped ones
    }

    bool next(Captured& frame) override {
        if (!capture_.read(frame.image) || frame.image.empty()) return false;
        frame.time = steadyNow();
        return true;
    }

    bool live() const override { return true; }

private:
    cv::VideoCapture capture_;
};

class VideoSource final : public Source {
public:
    VideoSource(const std::string& file, double fps) : capture_(file) {
        if (!capture_.isOpened()) throw Error("cannot open video " + file);
        const double rate = capture_.get(cv::CAP_PROP_FPS);
        const double nominalFps = std::isfinite(rate) && rate > 0
                                      ? rate
                                      : (std::isfinite(fps) && fps > 0 ? fps : 30.0);
        timestamps_ = detail::VideoTimestampGenerator(nominalFps);
    }

    bool next(Captured& frame) override {
        if (!capture_.read(frame.image) || frame.image.empty()) return false;
        frame.time = timestamps_.next(capture_.get(cv::CAP_PROP_POS_MSEC));
        return true;
    }

private:
    cv::VideoCapture capture_;
    detail::VideoTimestampGenerator timestamps_{30};
};

struct Entry {
    Timestamp time;
    std::string file;
};

std::vector<Entry> readList(const fs::path& file) {
    std::ifstream in(file);
    if (!in) throw Error("cannot read " + file.string());
    std::vector<Entry> entries;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream fields(line);
        long double seconds = 0;
        std::string name;
        if (!(fields >> seconds >> name)) throw Error("invalid line in " + file.string());
        entries.push_back({static_cast<Timestamp>(std::llroundl(seconds * 1e9L)), name});
    }
    return entries;
}

class DatasetSource final : public Source {
public:
    DatasetSource(const fs::path& dir, bool needDepth, double depthFactor)
        : dir_(dir), images_(readList(dir / "rgb.txt")), needDepth_(needDepth),
          depthFactor_(depthFactor) {
        if (needDepth_) depth_ = readList(dir / "depth.txt");
    }

    bool next(Captured& frame) override {
        while (index_ < images_.size()) {
            const auto& entry = images_[index_++];
            frame.depth.release();
            if (needDepth_ && !readDepth(entry.time, frame.depth)) continue;
            frame.image = read(entry.file, cv::IMREAD_COLOR);
            frame.time = entry.time;
            return true;
        }
        return false;
    }

private:
    cv::Mat read(const std::string& name, int flags) const {
        cv::Mat image = cv::imread((dir_ / name).string(), flags);
        if (image.empty()) throw Error("cannot read " + (dir_ / name).string());
        return image;
    }

    /// Depth and colour of RGB-D cameras are not always stamped alike: take the closest.
    bool readDepth(Timestamp time, cv::Mat& depth) {
        constexpr Timestamp kTolerance = 20'000'000;
        while (depthIndex_ + 1 < depth_.size() &&
               std::llabs(depth_[depthIndex_ + 1].time - time) <=
                   std::llabs(depth_[depthIndex_].time - time)) {
            ++depthIndex_;
        }
        if (depth_.empty() || std::llabs(depth_[depthIndex_].time - time) > kTolerance) return false;
        const cv::Mat raw = read(depth_[depthIndex_].file, cv::IMREAD_UNCHANGED);
        if (raw.type() != CV_16UC1) throw Error("depth images must be 16 bit gray");
        raw.convertTo(depth, CV_16UC1, 1000.0 / depthFactor_);
        return true;
    }

    fs::path dir_;
    std::vector<Entry> images_, depth_;
    std::size_t index_ = 0, depthIndex_ = 0;
    bool needDepth_;
    double depthFactor_;
};

}  // namespace

std::unique_ptr<Source> openSource(const Args& args, int width, int height, double fps,
                                   bool needDepth) {
    const int given = args.has("camera") + args.has("video") + args.has("dataset");
    if (given != 1) throw Error("give exactly one of --camera N, --video FILE or --dataset DIR");
    args.has("fast");  // only paced commands act on it, but every source accepts it
    if (args.has("dataset")) {
        const double factor = args.number("depth-factor", 1000);
        if (!(factor > 0)) throw Error("--depth-factor must be positive");
        return std::make_unique<DatasetSource>(args.get("dataset"), needDepth, factor);
    }
    if (needDepth) throw Error("RGB-D modes need --dataset with depth images");
    if (args.has("video")) return std::make_unique<VideoSource>(args.get("video"), fps);
    const int index = args.integer("camera", 0, 0, 1000);
    return std::make_unique<CameraSource>(index, width, height, fps);
}

DatasetWriter::DatasetWriter(const fs::path& dir) : dir_(dir) {
    if (fs::exists(dir / "rgb.txt")) throw Error(dir.string() + " already holds a recording");
    fs::create_directories(dir / "rgb");
    std::ofstream list(dir / "rgb.txt");
    list << "# timestamp filename\n";
    list.close();
    if (!list) throw Error("cannot write " + (dir / "rgb.txt").string());
}

void DatasetWriter::write(const Captured& frame) {
    std::ostringstream name;
    name << "rgb/" << std::setw(6) << std::setfill('0') << count_ << ".png";
    const std::vector<int> fastPng{cv::IMWRITE_PNG_COMPRESSION, 1};
    if (!cv::imwrite((dir_ / name.str()).string(), frame.image, fastPng)) {
        throw Error("cannot write " + (dir_ / name.str()).string());
    }
    std::ofstream list(dir_ / "rgb.txt", std::ios::app);
    list << frame.time / 1'000'000'000 << '.' << std::setw(9) << std::setfill('0')
         << frame.time % 1'000'000'000 << ' ' << name.str() << '\n';
    list.close();
    if (!list) throw Error("cannot write " + (dir_ / "rgb.txt").string());
    ++count_;
}

}  // namespace slam::cli
