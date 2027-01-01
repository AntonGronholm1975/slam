// SPDX-License-Identifier: GPL-3.0-or-later
#include "slam/core/engine.hpp"

#include <Atlas.h>
#include <KeyFrame.h>
#include <Map.h>
#include <MapPoint.h>
#include <System.h>
#include <Tracking.h>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <dlfcn.h>
#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>

namespace {

namespace fs = std::filesystem;
using slam::Error;
using slam::SensorMode;

bool isInertial(SensorMode mode) {
    return mode == SensorMode::MonocularInertial || mode == SensorMode::RgbdInertial;
}

bool isRgbd(SensorMode mode) {
    return mode == SensorMode::Rgbd || mode == SensorMode::RgbdInertial;
}

ORB_SLAM3::System::eSensor sensorType(SensorMode mode) {
    switch (mode) {
        case SensorMode::Monocular: return ORB_SLAM3::System::MONOCULAR;
        case SensorMode::MonocularInertial: return ORB_SLAM3::System::IMU_MONOCULAR;
        case SensorMode::Rgbd: return ORB_SLAM3::System::RGBD;
        case SensorMode::RgbdInertial: return ORB_SLAM3::System::IMU_RGBD;
    }
    throw Error("orbslam3: unsupported sensor mode");
}

std::string option(const slam::EngineConfig& config, const std::string& key,
                   const std::string& fallback) {
    const auto found = config.options.find(key);
    return found == config.options.end() ? fallback : found->second;
}

int intOption(const slam::EngineConfig& config, const std::string& key, int fallback) {
    const auto text = option(config, key, std::to_string(fallback));
    try {
        return std::stoi(text);
    } catch (const std::exception&) {
        throw Error("orbslam3: option '" + key + "' must be a number, got '" + text + "'");
    }
}

double numberOption(const slam::EngineConfig& config, const std::string& key, double fallback) {
    const auto text = option(config, key, std::to_string(fallback));
    try {
        return std::stod(text);
    } catch (const std::exception&) {
        throw Error("orbslam3: option '" + key + "' must be a number, got '" + text + "'");
    }
}

fs::path findVocabulary(const slam::EngineConfig& config) {
    std::vector<fs::path> candidates;
    const auto chosen = option(config, "vocabulary", "");
    if (!chosen.empty()) {
        candidates.push_back(chosen);
    } else if (const char* env = std::getenv("SLAM_ORB_VOCABULARY")) {
        candidates.push_back(env);
    } else {
        Dl_info self{};
        if (dladdr(reinterpret_cast<const void*>(&findVocabulary), &self) && self.dli_fname) {
            const auto dir = fs::absolute(self.dli_fname).parent_path();
            candidates.push_back(dir / "../share/slam/ORBvoc.txt");
            candidates.push_back(dir / "../../share/slam/ORBvoc.txt");  // multiarch lib dir
        }
    }
    for (const auto& file : candidates) {
        if (fs::is_regular_file(file)) return file;
    }
    throw Error("orbslam3: vocabulary not found; set SLAM_ORB_VOCABULARY to ORBvoc.txt");
}

std::string quoted(const std::string& text) {
    std::string out = "\"";
    for (char c : text) {
        if (c == '"' || c == '\\') out += '\\';
        out += c;
    }
    return out + '"';
}

/// ORB-SLAM3 reads its configuration from a file; this writes one from the engine config.
std::string settingsYaml(const slam::EngineConfig& config, bool rectifyRgbd) {
    const auto& camera = config.camera;
    const bool fisheye = camera.type == slam::CameraModel::Type::Fisheye;
    std::ostringstream out;
    // showpoint: the parser rejects integers where it expects real numbers.
    out << std::showpoint << std::setprecision(12);
    out << "%YAML:1.0\n"
        << "File.version: \"1.0\"\n"
        << "Camera.type: " << (fisheye ? "\"KannalaBrandt8\"" : "\"PinHole\"") << "\n"
        << "Camera1.fx: " << camera.fx << "\nCamera1.fy: " << camera.fy << "\n"
        << "Camera1.cx: " << camera.cx << "\nCamera1.cy: " << camera.cy << "\n";
    if (!rectifyRgbd) {
        const std::vector<const char*> names =
            fisheye ? std::vector<const char*>{"k1", "k2", "k3", "k4"}
                    : std::vector<const char*>{"k1", "k2", "p1", "p2", "k3"};
        for (std::size_t i = 0; i < camera.distortion.size() && i < names.size(); ++i) {
            out << "Camera1." << names[i] << ": " << camera.distortion[i] << "\n";
        }
    }
    out << "Camera.width: " << camera.width << "\nCamera.height: " << camera.height << "\n"
        << "Camera.fps: " << std::max(1, static_cast<int>(camera.fps + 0.5)) << "\n"
        << "Camera.RGB: 0\n";

    if (isRgbd(config.mode)) {
        out << "Stereo.ThDepth: " << numberOption(config, "depth_threshold", 40.0) << "\n"
            << "Stereo.b: " << numberOption(config, "baseline", 0.08) << "\n"
            << "RGBD.DepthMapFactor: " << 1000.0 << "\n";  // Depth16 is in millimetres
    }
    if (isInertial(config.mode)) {
        const auto& imu = *config.imu;
        out << "IMU.NoiseGyro: " << imu.gyroNoise << "\nIMU.NoiseAcc: " << imu.accelNoise << "\n"
            << "IMU.GyroWalk: " << imu.gyroWalk << "\nIMU.AccWalk: " << imu.accelWalk << "\n"
            << "IMU.Frequency: " << imu.frequency << "\n"
            << "IMU.T_b_c1: !!opencv-matrix\n   rows: 4\n   cols: 4\n   dt: f\n   data: [";
        const Eigen::Matrix4d T = imu.cameraToImu.matrix();
        for (int i = 0; i < 16; ++i) out << (i ? ", " : "") << T(i / 4, i % 4);
        out << "]\n";
    }

    out << "ORBextractor.nFeatures: " << intOption(config, "features", 1250) << "\n"
        << "ORBextractor.scaleFactor: " << 1.2 << "\n"
        << "ORBextractor.nLevels: 8\n"
        << "ORBextractor.iniThFAST: " << intOption(config, "fast_threshold", 20) << "\n"
        << "ORBextractor.minThFAST: " << intOption(config, "min_fast_threshold", 7) << "\n";
    for (const char* key : {"KeyFrameSize", "KeyFrameLineWidth", "GraphLineWidth", "PointSize",
                            "CameraSize", "CameraLineWidth", "ViewpointX", "ViewpointY",
                            "ViewpointZ", "ViewpointF"}) {
        out << "Viewer." << key << ": " << 1.0 << "\n";
    }

    out << "System.AtlasFormat: \"text\"\n";  // portable between CPU architectures
    if (!config.loadMapDir.empty()) {
        const auto atlas = fs::absolute(config.loadMapDir) / "atlas";
        out << "System.LoadAtlasFromFile: " << quoted(atlas.string()) << "\n";
    }
    return out.str();
}

class TemporaryFile {
public:
    explicit TemporaryFile(const std::string& content) {
        auto pattern = (fs::temp_directory_path() / "slam-orbslam3-XXXXXX.yaml").string();
        const int fd = mkstemps(pattern.data(), 5);
        if (fd < 0) throw Error("orbslam3: cannot create a temporary settings file");
        close(fd);
        path_ = pattern;
        std::ofstream out(path_);
        out << content;
        out.close();
        if (!out) throw Error("orbslam3: cannot write " + path_);
    }
    ~TemporaryFile() { unlink(path_.c_str()); }
    TemporaryFile(const TemporaryFile&) = delete;
    TemporaryFile& operator=(const TemporaryFile&) = delete;
    const std::string& path() const { return path_; }

private:
    std::string path_;
};

slam::Pose toPose(const Sophus::SE3f& transform) {
    slam::Pose pose = slam::Pose::Identity();
    pose.linear() = transform.unit_quaternion().cast<double>().normalized().toRotationMatrix();
    pose.translation() = transform.translation().cast<double>();
    return pose;
}

class OrbSlam3Engine final : public slam::ISlamEngine {
public:
    slam::EngineInfo info() const override {
        return {"orbslam3", "1.0-slam-sdk",
                {SensorMode::Monocular, SensorMode::MonocularInertial, SensorMode::Rgbd,
                 SensorMode::RgbdInertial}};
    }

    void start(const slam::EngineConfig& config) override {
        std::lock_guard<std::mutex> apiLock(apiMutex_);
        if (system_) throw Error("orbslam3: already started");
        config.camera.validate();
        if (isRgbd(config.mode) && config.camera.type == slam::CameraModel::Type::Fisheye) {
            throw Error("orbslam3: fisheye RGB-D is not supported");
        }
        if (isInertial(config.mode) && !config.imu) {
            throw Error("orbslam3: inertial modes need an IMU model");
        }
        if (config.localizationOnly && config.loadMapDir.empty()) {
            throw Error("orbslam3: localization needs a map");
        }
        if (!config.loadMapDir.empty() && !fs::is_regular_file(config.loadMapDir / "atlas.osa")) {
            throw Error("orbslam3: no atlas.osa in " + config.loadMapDir.string());
        }
        const auto vocabulary = findVocabulary(config);
        rectifyRgbd_ = isRgbd(config.mode) &&
                       std::any_of(config.camera.distortion.begin(), config.camera.distortion.end(),
                                   [](double coefficient) { return coefficient != 0.0; });
        if (rectifyRgbd_) {
            const auto& camera = config.camera;
            const cv::Mat intrinsics =
                (cv::Mat_<double>(3, 3) << camera.fx, 0.0, camera.cx, 0.0, camera.fy, camera.cy,
                 0.0, 0.0, 1.0);
            const cv::Mat distortion(static_cast<int>(camera.distortion.size()), 1, CV_64F,
                                     const_cast<double*>(camera.distortion.data()));
            cv::initUndistortRectifyMap(intrinsics, distortion, cv::Mat(), intrinsics,
                                        cv::Size(camera.width, camera.height), CV_16SC2,
                                        rgbdMap1_, rgbdMap2_);
        }
        const TemporaryFile settings(settingsYaml(config, rectifyRgbd_));

        config_ = config;
        finished_ = false;
        lastTime_.reset();
        try {
            system_ = std::make_unique<ORB_SLAM3::System>(vocabulary.string(), settings.path(),
                                                          sensorType(config.mode), false);
        } catch (const std::exception& e) {
            throw Error("orbslam3: cannot start, for example because the map was made with another "
                        "vocabulary: " + std::string(e.what()));
        }
        if (config.localizationOnly && !system_->LocalizeInLoadedMap()) {
            system_.reset();
            throw Error("orbslam3: the loaded map is empty");
        }
    }

    slam::TrackingResult process(const slam::Frame& frame) override {
        std::lock_guard<std::mutex> apiLock(apiMutex_);
        if (!system_ || finished_) throw Error("orbslam3: not running");
        if (lastTime_ && frame.time <= *lastTime_) {
            throw Error("orbslam3: frame times must increase");
        }
        const cv::Mat gray = toGray(frame.image);
        const double time = slam::toSeconds(frame.time);

        std::vector<ORB_SLAM3::IMU::Point> imu;
        if (isInertial(config_.mode)) {
            for (const auto& sample : frame.imu) {
                const auto& a = sample.acceleration;
                const auto& w = sample.angularVelocity;
                imu.emplace_back(a.x(), a.y(), a.z(), w.x(), w.y(), w.z(),
                                 slam::toSeconds(sample.time));
            }
        }

        Sophus::SE3f cameraFromMap;
        if (isRgbd(config_.mode)) {
            const auto& d = frame.depth;
            if (d.empty() || d.format != slam::PixelFormat::Depth16 || d.width != gray.cols ||
                d.height != gray.rows) {
                throw Error("orbslam3: RGB-D needs a Depth16 image of the same size");
            }
            const cv::Mat depth(d.height, d.width, CV_16UC1, const_cast<std::uint8_t*>(d.data),
                                d.stride);
            if (rectifyRgbd_) {
                cv::Mat rectifiedGray, rectifiedDepth;
                cv::remap(gray, rectifiedGray, rgbdMap1_, rgbdMap2_, cv::INTER_LINEAR);
                cv::remap(depth, rectifiedDepth, rgbdMap1_, rgbdMap2_, cv::INTER_NEAREST);
                cameraFromMap = system_->TrackRGBD(rectifiedGray, rectifiedDepth, time, imu);
            } else {
                cameraFromMap = system_->TrackRGBD(gray, depth.clone(), time, imu);
            }
        } else {
            cameraFromMap = system_->TrackMonocular(gray, time, imu);
        }
        lastTime_ = frame.time;

        slam::TrackingResult result;
        result.time = frame.time;
        switch (system_->GetTrackingState()) {
            case ORB_SLAM3::Tracking::OK:
            case ORB_SLAM3::Tracking::OK_KLT:
                result.state = slam::TrackingState::Tracking;
                result.pose = toPose(cameraFromMap.inverse());
                break;
            case ORB_SLAM3::Tracking::RECENTLY_LOST:
            case ORB_SLAM3::Tracking::LOST:
                result.state = slam::TrackingState::Lost;
                break;
            default:
                result.state = slam::TrackingState::NotInitialized;
        }
        return result;
    }

    slam::MapSnapshot snapshot() override {
        std::lock_guard<std::mutex> apiLock(apiMutex_);
        return snapshotLocked();
    }

    void saveMap(const fs::path& dir) override {
        std::lock_guard<std::mutex> apiLock(apiMutex_);
        if (!system_) throw Error("orbslam3: not running");
        system_->Shutdown();
        finished_ = true;
        if (snapshotLocked().keyframes.empty()) throw Error("orbslam3: nothing has been mapped");
        const auto file = fs::absolute(dir) / "atlas";
        fs::remove(file.string() + ".osa");
        system_->SaveAtlasFile(file.string());
        if (!fs::is_regular_file(file.string() + ".osa")) {
            throw Error("orbslam3: could not write the map to " + dir.string());
        }
        std::size_t maps = 0;
        for (auto* map : system_->GetAtlas()->GetAllMaps()) maps += map->KeyFramesInMap() > 0;
        if (maps > 1) {
            std::cerr << "orbslam3: " << maps << " unconnected maps; only the largest is exported. "
                      << "Revisit known places so they can be merged." << std::endl;
        }
    }

    void stop() override {
        std::lock_guard<std::mutex> apiLock(apiMutex_);
        system_.reset();
    }

private:
    slam::MapSnapshot snapshotLocked() {
        if (!system_) throw Error("orbslam3: not running");
        auto* atlas = system_->GetAtlas();
        ORB_SLAM3::Map* map = nullptr;
        if (finished_) {
            // The engine can hold several unconnected maps; report the largest.
            std::size_t largestMapSize = 0;
            for (auto* candidate : atlas->GetAllMaps()) {
                std::lock_guard<std::mutex> lock(candidate->mMutexMapUpdate);
                const auto size = candidate->KeyFramesInMap();
                if (!candidate->IsBad() && (!map || size > largestMapSize)) {
                    map = candidate;
                    largestMapSize = size;
                }
            }
        } else {
            for (;;) {
                // GetCurrentMap holds the atlas mutex; a merge may replace and mark this map bad
                // between selection and lock acquisition, so validate while holding the map lock.
                map = atlas->GetCurrentMap();
                std::unique_lock<std::mutex> lock(map->mMutexMapUpdate);
                if (map->IsBad()) continue;
                return snapshotOf(map);
            }
        }

        if (!map) return {};
        std::lock_guard<std::mutex> lock(map->mMutexMapUpdate);
        return map->IsBad() ? slam::MapSnapshot{} : snapshotOf(map);
    }
    slam::MapSnapshot snapshotOf(ORB_SLAM3::Map* map) const {
        slam::MapSnapshot result;
        auto keyframes = map->GetAllKeyFrames();
        std::sort(keyframes.begin(), keyframes.end(), ORB_SLAM3::KeyFrame::lId);
        for (auto* kf : keyframes) {
            if (kf->isBad()) continue;
            result.keyframes.push_back(
                {kf->mnId, static_cast<slam::Timestamp>(kf->mTimeStamp * 1e9),
                 toPose(kf->GetPoseInverse())});
        }
        for (auto* point : map->GetAllMapPoints()) {
            if (point->isBad()) continue;
            result.points.push_back(point->GetWorldPos().cast<double>());
        }
        return result;
    }

    cv::Mat toGray(const slam::ImageView& image) const {
        if (image.empty() || image.width != config_.camera.width ||
            image.height != config_.camera.height) {
            throw Error("orbslam3: image size differs from the camera calibration");
        }
        auto* data = const_cast<std::uint8_t*>(image.data);
        cv::Mat gray;
        switch (image.format) {
            case slam::PixelFormat::Gray8:
                return cv::Mat(image.height, image.width, CV_8UC1, data, image.stride).clone();
            case slam::PixelFormat::Bgr8:
            case slam::PixelFormat::Rgb8:
                cv::cvtColor(cv::Mat(image.height, image.width, CV_8UC3, data, image.stride), gray,
                             image.format == slam::PixelFormat::Bgr8 ? cv::COLOR_BGR2GRAY
                                                                     : cv::COLOR_RGB2GRAY);
                return gray;
            default:
                throw Error("orbslam3: unsupported image format");
        }
    }

    slam::EngineConfig config_;
    // Reset clears/replaces the Atlas outside the per-map update lock.
    std::mutex apiMutex_;
    std::unique_ptr<ORB_SLAM3::System> system_;
    std::optional<slam::Timestamp> lastTime_;
    cv::Mat rgbdMap1_, rgbdMap2_;
    bool rectifyRgbd_ = false;
    bool finished_ = false;
};

}  // namespace

SLAM_EXPORT_ENGINE("orbslam3", OrbSlam3Engine)
