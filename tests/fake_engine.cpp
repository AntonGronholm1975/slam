// A deterministic stand-in for a real engine, used by tests and to try the tools without ORB-SLAM3.
// Every non-black frame moves the camera 0.1 units forward.
#include "slam/core/engine.hpp"

#include <cstdlib>
#include <fstream>

namespace {

class FakeEngine : public slam::ISlamEngine {
public:
    slam::EngineInfo info() const override {
        return {"fake", "1", {slam::SensorMode::Monocular, slam::SensorMode::Rgbd}};
    }

    void start(const slam::EngineConfig& config) override {
        config.camera.validate();
        frames_ = 0;
        localizationOnly_ = config.localizationOnly;
        mapped_ = 0;
        if (!config.loadMapDir.empty()) {
            std::ifstream in(config.loadMapDir / "fake.map");
            if (!(in >> mapped_)) throw slam::Error("fake: cannot load map");
        }
        running_ = true;
    }

    slam::TrackingResult process(const slam::Frame& frame) override {
        if (!running_) throw slam::Error("fake: not started");
        if (frame.image.empty()) throw slam::Error("fake: empty image");
        if (frame.image.width <= 0 || frame.image.height <= 0 ||
            frame.image.stride < rowBytes(frame.image)) {
            throw slam::Error("fake: invalid image size");
        }
        slam::TrackingResult result;
        result.time = frame.time;
        if (black(frame.image)) {
            result.state = frames_ ? slam::TrackingState::Lost : slam::TrackingState::NotInitialized;
            return result;
        }
        result.state = slam::TrackingState::Tracking;
        result.pose = poseAt(frames_);
        ++frames_;
        if (!localizationOnly_ && frames_ > mapped_) mapped_ = frames_;
        return result;
    }

    slam::MapSnapshot snapshot() override {
        slam::MapSnapshot map;
        for (int i = 0; i < mapped_; i += 5) {
            map.keyframes.push_back({static_cast<std::uint64_t>(i / 5), i * 100000000LL, poseAt(i)});
            map.points.emplace_back(1.0, 0.0, 0.1 * i);
        }
        return map;
    }

    void saveMap(const std::filesystem::path& dir) override {
        std::ofstream out(dir / "fake.map");
        out << mapped_ << '\n';
        out.close();
        if (!out) throw slam::Error("fake: cannot save map");
    }

    void stop() override {
        running_ = false;
        // Lets tests of the command line tool see that the engine was shut down properly.
        if (const char* file = std::getenv("SLAM_FAKE_STOPPED")) std::ofstream(file) << "stopped\n";
    }

private:
    static slam::Pose poseAt(int frame) {
        slam::Pose pose = slam::Pose::Identity();
        pose.translation().z() = 0.1 * frame;
        return pose;
    }

    static std::size_t rowBytes(const slam::ImageView& image) {
        std::size_t channels = 1;
        if (image.format == slam::PixelFormat::Rgb8 || image.format == slam::PixelFormat::Bgr8)
            channels = 3;
        else if (image.format == slam::PixelFormat::Depth16)
            channels = 2;
        return static_cast<std::size_t>(image.width) * channels;
    }

    static bool black(const slam::ImageView& image) {
        for (int y = 0; y < image.height; ++y) {
            const auto* row = image.data + y * image.stride;
            for (std::size_t x = 0; x < rowBytes(image); ++x) {
                if (row[x]) return false;
            }
        }
        return true;
    }

    int frames_ = 0;
    int mapped_ = 0;
    bool localizationOnly_ = false;
    bool running_ = false;
};

}  // namespace

SLAM_EXPORT_ENGINE("fake", FakeEngine)
