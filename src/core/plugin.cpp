#include "slam/core/plugin.hpp"

#include <dlfcn.h>

#include <cstdlib>
#include <sstream>

namespace slam {

EnginePtr loadEngine(const std::filesystem::path& library) {
    // The handle is never closed: engines may leave threads and static objects behind.
    std::error_code ec;
    auto path = library;
    if (!library.has_parent_path() && std::filesystem::exists(library, ec)) path = "./" / library;
    void* handle = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle) throw Error(std::string("cannot load engine: ") + dlerror());

    using Entry = const EnginePlugin* (*)();
    const auto entry = reinterpret_cast<Entry>(dlsym(handle, "slam_engine_plugin"));
    if (!entry) throw Error(library.string() + " is not an engine plugin");

    const EnginePlugin* plugin = entry();
    if (plugin->apiVersion != kEngineApiVersion) {
        throw Error(library.string() + " uses engine API version " +
                    std::to_string(plugin->apiVersion) + ", expected " +
                    std::to_string(kEngineApiVersion));
    }
    return EnginePtr(plugin->create(), plugin->destroy);
}

EnginePtr loadEngineByName(const std::string& name) {
    namespace fs = std::filesystem;
    if (name.find('/') != std::string::npos || fs::path(name).extension() == ".so" ||
        name.find(".so.") != std::string::npos) {
        return loadEngine(name);
    }

    const std::string file = "libslam_engine_" + name + ".so";
    std::vector<fs::path> dirs;
    if (const char* env = std::getenv("SLAM_PLUGIN_PATH")) {
        std::istringstream list(env);
        for (std::string dir; std::getline(list, dir, ':');) {
            if (!dir.empty()) dirs.emplace_back(dir);
        }
    }
    std::error_code ec;
    const auto program = fs::read_symlink("/proc/self/exe", ec);
    if (!ec) {
        dirs.push_back(program.parent_path());
        dirs.push_back(program.parent_path().parent_path() / "lib");
    }
    for (const auto& dir : dirs) {
        if (fs::exists(dir / file, ec)) return loadEngine(dir / file);
    }
    throw Error("engine '" + name + "' not found (" + file + "); set SLAM_PLUGIN_PATH");
}

}  // namespace slam
