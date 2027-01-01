#pragma once

#include "slam/core/camera.hpp"
#include "slam/core/types.hpp"

#include <filesystem>
#include <map>
#include <string>

namespace slam {

enum class SensorMode { Monocular, MonocularInertial, Rgbd, RgbdInertial };

const char* toString(SensorMode mode);
SensorMode sensorModeFromString(const std::string& name);

struct ImuModel {
    double gyroNoise = 0, accelNoise = 0;  ///< noise densities
    double gyroWalk = 0, accelWalk = 0;  ///< random walks
    double frequency = 0;  ///< Hz
    Pose cameraToImu = Pose::Identity();  ///< T_imu_camera
};

struct EngineConfig {
    SensorMode mode = SensorMode::Monocular;
    CameraModel camera;
    std::optional<ImuModel> imu;
    /// Engine directory of an existing map to load, empty to start a new map.
    std::filesystem::path loadMapDir;
    /// Track against the loaded map without extending it.
    bool localizationOnly = false;
    /// Engine specific settings, documented by each plugin.
    std::map<std::string, std::string> options;
};

struct EngineInfo {
    std::string name;
    std::string version;
    std::vector<SensorMode> modes;
};

/// A SLAM engine. Calls must come from one thread at a time.
class ISlamEngine {
public:
    virtual ~ISlamEngine() = default;

    virtual EngineInfo info() const = 0;
    virtual void start(const EngineConfig& config) = 0;
    virtual TrackingResult process(const Frame& frame) = 0;
    virtual MapSnapshot snapshot() = 0;
    /// Writes the engine's own files into an existing directory. Call after the last frame.
    virtual void saveMap(const std::filesystem::path& dir) = 0;
    virtual void stop() = 0;
};

inline constexpr std::uint32_t kEngineApiVersion = 1;

struct EnginePlugin {
    std::uint32_t apiVersion;
    const char* name;
    ISlamEngine* (*create)();
    void (*destroy)(ISlamEngine*);
};

}  // namespace slam

/// Put once in a plugin source file to make `EngineClass` loadable.
#define SLAM_EXPORT_ENGINE(engineName, EngineClass)                                      \
    extern "C" __attribute__((visibility("default"))) const slam::EnginePlugin*          \
    slam_engine_plugin() {                                                               \
        static const slam::EnginePlugin plugin{                                          \
            slam::kEngineApiVersion, engineName,                                         \
            []() -> slam::ISlamEngine* { return new EngineClass(); },                    \
            [](slam::ISlamEngine* engine) { delete engine; }};                           \
        return &plugin;                                                                  \
    }
