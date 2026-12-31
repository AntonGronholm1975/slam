#pragma once

#include "slam/core/engine.hpp"

#include <filesystem>
#include <functional>
#include <memory>
#include <string>

namespace slam {

using EnginePtr = std::unique_ptr<ISlamEngine, std::function<void(ISlamEngine*)>>;

/// Loads an engine plugin from a shared library file.
EnginePtr loadEngine(const std::filesystem::path& library);

/// Loads `libslam_engine_<name>.so`, searching $SLAM_PLUGIN_PATH and then next to the program.
/// `name` may also be a path to a library.
EnginePtr loadEngineByName(const std::string& name);

}  // namespace slam
