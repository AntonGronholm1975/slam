#include "commands.hpp"
#include "source.hpp"

#include "slam/core/plugin.hpp"
#include "slam/map/bundle.hpp"
#include "slam/map/floorplan.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <iostream>
#include <set>
#include <thread>

namespace slam::cli {
namespace {

namespace fs = std::filesystem;

const char* stateName(TrackingState state) {
    switch (state) {
        case TrackingState::NotInitialized: return "initializing";
        case TrackingState::Tracking: return "tracking";
        case TrackingState::Lost: return "lost";
    }
    return "unknown";
}

Frame toFrame(const Captured& captured) {
    Frame frame;
    frame.time = captured.time;
    const auto& image = captured.image;
    frame.image = {image.data, image.cols, image.rows, image.step,
                   image.channels() == 1 ? PixelFormat::Gray8 : PixelFormat::Bgr8};
    if (!captured.depth.empty()) {
        const auto& depth = captured.depth;
        frame.depth = {depth.data, depth.cols, depth.rows, depth.step, PixelFormat::Depth16};
    }
    return frame;
}

/// Delays recorded frames to their original pace, which the engine's mapping threads expect.
class Pacer {
public:
    explicit Pacer(bool enabled) : enabled_(enabled) {}
    template <typename PollInput>
    bool wait(Timestamp time, PollInput&& pollInput) {
        if (!enabled_) return !interrupted();
        if (!started_) {
            start_ = std::chrono::steady_clock::now();
            first_ = time;
            started_ = true;
        }
        const auto deadline = start_ + std::chrono::nanoseconds(time - first_);
        while (true) {
            if (interrupted()) return false;
            if (pollInput()) return false;
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) return true;
            std::this_thread::sleep_until(
                std::min(deadline, now + std::chrono::milliseconds(10)));
        }
    }

private:
    bool enabled_, started_ = false;
    std::chrono::steady_clock::time_point start_;
    Timestamp first_ = 0;
};

/// Stops a started engine, also when an error ends the command.
class EngineStopper {
public:
    explicit EngineStopper(ISlamEngine& engine) : engine_(&engine) {}
    ~EngineStopper() {
        if (!engine_) return;
        try {
            engine_->stop();
        } catch (const std::exception& e) {
            std::cerr << "error: " << e.what() << std::endl;
        }
    }
    EngineStopper(const EngineStopper&) = delete;
    EngineStopper& operator=(const EngineStopper&) = delete;
    void stop() {
        auto* engine = engine_;
        engine_ = nullptr;
        engine->stop();
    }

private:
    ISlamEngine* engine_;
};

std::map<std::string, std::string> engineOptions(const Args& args) {
    std::map<std::string, std::string> options;
    for (const auto& entry : args.all("option")) {
        const auto equals = entry.second.find('=');
        if (equals == std::string::npos) throw Error("--option expects key=value");
        options[entry.second.substr(0, equals)] = entry.second.substr(equals + 1);
    }
    return options;
}

std::vector<std::pair<double, std::string>> timedMarkOptions(const Args& args) {
    std::vector<std::pair<double, std::string>> marks;
    for (const auto& entry : args.all("mark-at")) {
        const auto colon = entry.second.find(':');
        try {
            if (colon == std::string::npos || colon + 1 == entry.second.size()) throw Error("");
            marks.emplace_back(std::stod(entry.second.substr(0, colon)),
                               entry.second.substr(colon + 1));
        } catch (const std::exception&) {
            throw Error("--mark-at expects SECONDS:NAME");
        }
    }
    return marks;
}

struct NamedMark {
    std::string name;
    MarkRecorder recorder;
};

struct LateTimedMark {
    std::string name;
    double placedAt;
    double lateBy;
};

bool addMark(std::vector<NamedMark>& marks, const std::string& name, const Pose& pose,
             const MapSnapshot& snapshot) {
    for (const auto& mark : marks) {
        if (mark.name == name) {
            std::cerr << "a mark named '" << name << "' exists already" << std::endl;
            return false;
        }
    }
    NamedMark mark{name, {}};
    mark.recorder.add(name, pose, snapshot);
    marks.push_back(std::move(mark));
    std::cerr << "marked '" << name << "'" << std::endl;
    return true;
}

bool pollMappingCommands(CommandInput& input, bool& stop, std::vector<std::string>& names) {
    for (const auto& line : input.poll()) {
        if (line == "stop" || line == "q") stop = true;
        else if (line.rfind("mark ", 0) == 0) names.push_back(line.substr(5));
        else if (!line.empty()) std::cerr << "commands: mark <name>, stop" << std::endl;
    }
    return stop;
}

bool pollLocalizeCommands(CommandInput& input, bool& stop) {
    for (const auto& command : input.poll()) stop = stop || command == "stop" || command == "q";
    return stop;
}

/// True if `extended` holds keyframes of `old` as well as newer ones.
bool connected(const MapSnapshot& old, const MapSnapshot& extended) {
    std::set<std::uint64_t> oldIds;
    std::uint64_t lastOldId = 0;
    for (const auto& keyframe : old.keyframes) {
        oldIds.insert(keyframe.id);
        lastOldId = std::max<std::uint64_t>(lastOldId, keyframe.id);
    }
    bool hasOld = false, hasNew = false;
    for (const auto& keyframe : extended.keyframes) {
        hasOld = hasOld || oldIds.count(keyframe.id) > 0;
        hasNew = hasNew || keyframe.id > lastOldId;
    }
    return hasOld && hasNew;
}

}  // namespace

int map(const Args& args) {
    const fs::path out = args.require("out");
    const fs::path previous = args.get("load");

    MapBundle existing;
    if (!previous.empty()) {
        existing = MapBundle::load(previous);
        if (fs::exists(out) && fs::equivalent(out, previous)) {
            throw Error("--out must differ from --load, so the old map survives a failed run");
        }
    }
    if (fs::exists(fs::symlink_status(out))) {
        throw Error("--out already exists; choose a new path");
    }

    EngineConfig config;
    config.mode = sensorModeFromString(
        args.get("mode", previous.empty() ? "mono" : toString(existing.mode)));
    if (!previous.empty() && args.has("mode") && config.mode != existing.mode) {
        throw Error("--mode must match the loaded map's " + std::string(toString(existing.mode)) +
                    " mode");
    }
    if (config.mode == SensorMode::MonocularInertial || config.mode == SensorMode::RgbdInertial) {
        throw Error("the command line tool has no IMU input yet; use the library for IMU modes");
    }
    if (args.has("calib")) config.camera = CameraModel::load(args.get("calib"));
    else if (!previous.empty()) config.camera = existing.camera;
    else throw Error("--calib is required (create it with `slam calibrate`)");
    config.options = engineOptions(args);
    if (!previous.empty()) config.loadMapDir = MapBundle::engineDir(previous);

    auto timedMarks = timedMarkOptions(args);
    auto source = openSource(args, config.camera.width, config.camera.height, config.camera.fps,
                             config.mode == SensorMode::Rgbd);
    auto engine = loadEngineByName(
        args.get("engine", previous.empty() ? "orbslam3" : existing.engine));
    const auto engineInfo = engine->info();
    if (!previous.empty() && engineInfo.name != existing.engine) {
        throw Error("the map was made with the " + existing.engine + " engine");
    }

    const bool fast = args.has("fast");
    Preview preview(args);
    Viewer viewer(args);
    args.rejectUnknown();
    viewer.camera(config.camera);

    Pacer pacer(!source->live() && !fast);
    CommandInput input;
    engine->start(config);
    EngineStopper stopper(*engine);
    std::cerr << "Mapping. Type `mark <name>` to remember this place, `stop` or Ctrl-C to save."
              << std::endl;

    std::vector<NamedMark> marks;
    for (const auto& mark : existing.marks) {
        Pose pose = Pose::Identity();
        pose.translation() = mark.position;
        NamedMark inherited{mark.name, {}};
        inherited.recorder.add(mark.name, pose, existing.map);
        marks.push_back(std::move(inherited));
    }
    TrackingState state = TrackingState::NotInitialized;
    std::size_t frames = 0, tracked = 0, unnamed = 0;
    std::optional<Timestamp> firstTime;
    Captured captured;
    bool stop = false;
    std::optional<Pose> lastPose;
    auto recordMarksAt = [&](const std::vector<std::string>& names,
                             const std::optional<Pose>& pose,
                             const std::vector<LateTimedMark>& lateMarks) {
        if (names.empty()) return;
        if (!pose) {
            std::cerr << "cannot mark while not tracking" << std::endl;
            return;
        }
        const auto snapshot = engine->snapshot();
        if (snapshot.keyframes.empty()) std::cerr << "no map to mark yet" << std::endl;
        else {
            for (const auto& name : names) {
                if (!addMark(marks, name, *pose, snapshot)) continue;
                for (const auto& late : lateMarks) {
                    if (late.name != name) continue;
                    std::cerr << "warning: timed mark '" << name << "' placed at "
                              << late.placedAt << " s, " << late.lateBy << " s late"
                              << std::endl;
                    break;
                }
            }
        }
    };
    while (!stop && !interrupted() && source->next(captured)) {
        std::vector<std::string> names;
        std::vector<LateTimedMark> lateMarks;
        if (!pacer.wait(captured.time, [&] { return pollMappingCommands(input, stop, names); })) {
            recordMarksAt(names, lastPose, lateMarks);
            break;
        }
        const auto result = engine->process(toFrame(captured));
        ++frames;
        if (result.pose) ++tracked;
        lastPose = result.pose;
        if (result.state != state) {
            state = result.state;
            std::cerr << "frame " << frames << ": " << stateName(state) << std::endl;
        }
        if (!firstTime) firstTime = captured.time;

        viewer.frame(captured.time, captured.image, result);
        if (viewer.wantsMap(captured.time)) {
            const auto snapshot = engine->snapshot();
            viewer.map(snapshot);
            std::vector<Mark> placed;
            for (const auto& mark : marks) {
                try {
                    const auto resolved = mark.recorder.resolve(snapshot);
                    placed.insert(placed.end(), resolved.begin(), resolved.end());
                } catch (const Error&) {
                    // Not part of the map that is being built right now.
                }
            }
            viewer.marks(placed);
        }

        pollMappingCommands(input, stop, names);
        const int key = preview.show(captured.image, std::string(stateName(state)) +
                                                         "   m: mark   q: save and quit");
        if (key == 'q' || key == 27) stop = true;
        if (key == 'm') names.push_back("mark" + std::to_string(++unnamed));
        const double elapsed = toSeconds(captured.time - *firstTime);
        for (auto it = timedMarks.begin(); it != timedMarks.end();) {
            if (result.pose && elapsed >= it->first) {
                names.push_back(it->second);
                if (elapsed > it->first) {
                    lateMarks.push_back({it->second, elapsed, elapsed - it->first});
                }
                it = timedMarks.erase(it);
            } else {
                ++it;
            }
        }
        if (names.empty()) continue;
        recordMarksAt(names, result.pose, lateMarks);
    }
    if (frames == 0) throw Error("no frames received");
    std::cerr << "tracked " << tracked << " of " << frames << " frames; saving..." << std::endl;
    if (tracked == 0) {
        throw Error("tracking never started; move the camera sideways in a textured scene");
    }

    if (!out.parent_path().empty()) fs::create_directories(out.parent_path());
    if (!fs::create_directory(out)) {
        throw Error("--out already exists; choose a new path");
    }
    /// Removes the unfinished map, so that the same path can be used again.
    struct Unfinished {
        const fs::path& path;
        bool saved = false;
        ~Unfinished() {
            std::error_code ec;
            if (!saved && !fs::exists(path / "manifest.json", ec)) fs::remove_all(path, ec);
        }
    } unfinished{out};
    if (!fs::create_directory(MapBundle::engineDir(out))) {
        throw Error("cannot create map engine directory");
    }
    engine->saveMap(MapBundle::engineDir(out));

    MapBundle bundle;
    bundle.engine = engineInfo.name;
    bundle.engineVersion = engineInfo.version;
    bundle.mode = config.mode;
    bundle.camera = config.camera;
    bundle.metricScale = previous.empty() ? config.mode == SensorMode::Rgbd : existing.metricScale;
    bundle.map = engine->snapshot();
    if (!previous.empty() && !connected(existing.map, bundle.map)) {
        throw Error("the new recording was never connected to the old map; start or pass through "
                    "a place the old map knows (the old map is unchanged)");
    }
    for (const auto& mark : marks) {
        try {
            const auto resolved = mark.recorder.resolve(bundle.map);
            bundle.marks.insert(bundle.marks.end(), resolved.begin(), resolved.end());
        } catch (const Error& e) {
            std::cerr << "warning: " << e.what() << std::endl;
        }
    }
    bundle.save(out);
    unfinished.saved = true;
    viewer.map(bundle.map);
    viewer.marks(bundle.marks);
    stopper.stop();
    std::cerr << "saved " << bundle.map.keyframes.size() << " keyframes, "
              << bundle.map.points.size() << " points and " << bundle.marks.size() << " marks to "
              << out.string() << std::endl;
    if (!previous.empty()) carryAlignment(previous, out);
    return 0;
}

FrameCounts followCamera(const Args& args, const fs::path& dir, const MapBundle& bundle,
                         Viewer& viewer, const FrameHandler& onFrame,
                         const std::function<void()>& onEnd) {
    EngineConfig config;
    config.mode = bundle.mode;
    config.camera = args.has("calib") ? CameraModel::load(args.get("calib")) : bundle.camera;
    config.options = engineOptions(args);
    config.loadMapDir = MapBundle::engineDir(dir);
    config.localizationOnly = true;

    auto source = openSource(args, config.camera.width, config.camera.height, config.camera.fps,
                             config.mode == SensorMode::Rgbd);
    auto engine = loadEngineByName(args.get("engine", bundle.engine));
    if (engine->info().name != bundle.engine) {
        throw Error("the map was made with the " + bundle.engine + " engine");
    }
    const bool fast = args.has("fast");
    Preview preview(args);
    args.rejectUnknown();
    if (viewer.enabled()) {
        viewer.camera(config.camera);
        if (const auto aligned = AlignedPlan::load(dir)) viewer.plan(*aligned);
        viewer.map(bundle.map);
        viewer.marks(bundle.marks);
    }

    Pacer pacer(!source->live() && !fast);
    CommandInput input;
    engine->start(config);
    std::cerr << "Localizing. Type `stop` or press Ctrl-C to end." << std::endl;

    EngineStopper stopper(*engine);
    /// Makes sure that the call is made before the engine shuts down, also after an error.
    class AtEnd {
    public:
        explicit AtEnd(const std::function<void()>& call) : call_(call) {}
        ~AtEnd() {
            if (done_) return;
            try {
                finish();
            } catch (const std::exception& e) {
                std::cerr << "error: " << e.what() << std::endl;
            }
        }
        AtEnd(const AtEnd&) = delete;
        AtEnd& operator=(const AtEnd&) = delete;
        void finish() {
            done_ = true;
            if (call_) call_();
        }

    private:
        const std::function<void()>& call_;
        bool done_ = false;
    };
    AtEnd atEnd(onEnd);
    Captured captured;
    FrameCounts counts;
    bool stop = false;
    while (!stop && !interrupted() && source->next(captured)) {
        if (!pacer.wait(captured.time, [&] { return pollLocalizeCommands(input, stop); })) break;
        const Timestamp received = steadyNow();
        const auto result = engine->process(toFrame(captured));
        ++counts.frames;
        if (result.pose) ++counts.tracked;
        viewer.frame(captured.time, captured.image, result);
        if (!onFrame(result, received)) stop = true;
        pollLocalizeCommands(input, stop);
        const int key = preview.show(captured.image, stateName(result.state));
        if (key == 'q' || key == 27) stop = true;
    }
    atEnd.finish();
    stopper.stop();
    return counts;
}

int localize(const Args& args, std::ostream& out) {
    const fs::path dir = args.require("map");
    const auto bundle = MapBundle::load(dir);
    const auto aligned = AlignedPlan::load(dir);
    Viewer viewer(args);
    const auto counts = followCamera(args, dir, bundle, viewer, [&](const TrackingResult& result, Timestamp) {
        nlohmann::json line{{"time_ns", result.time}, {"state", stateName(result.state)}};
        if (result.pose) {
            const Eigen::Vector3d p = result.pose->translation();
            const Eigen::Quaterniond q(result.pose->linear());
            line["position"] = {p.x(), p.y(), p.z()};
            line["orientation_xyzw"] = {q.x(), q.y(), q.z(), q.w()};
            if (aligned) {
                const auto world = aligned->alignment.toWorld(*result.pose);
                line["world"] = {{"x", world.x}, {"y", world.y}, {"heading", world.heading}};
            }
        }
        out << line.dump() << std::endl;
        return true;
    });
    std::cerr << "localized " << counts.tracked << " of " << counts.frames << " frames" << std::endl;
    return counts.tracked > 0 ? 0 : 2;
}

int show(const Args& args) {
    const fs::path dir = args.require("map");
    const auto bundle = MapBundle::load(dir);
    const auto aligned = AlignedPlan::load(dir);
    Viewer viewer(args, true);
    args.rejectUnknown();
    if (aligned) viewer.plan(*aligned);
    viewer.map(bundle.map);
    viewer.marks(bundle.marks);
    return 0;
}

int info(const Args& args, std::ostream& out) {
    const fs::path dir = args.require("map");
    const auto bundle = MapBundle::load(dir);
    const auto aligned = AlignedPlan::load(dir);
    args.rejectUnknown();
    out << "engine:    " << bundle.engine << " " << bundle.engineVersion << "\n"
        << "mode:      " << toString(bundle.mode) << "\n"
        << "camera:    " << bundle.camera.width << "x" << bundle.camera.height << "\n"
        << "scale:     " << (bundle.metricScale ? "metres" : "unknown (not metric)") << "\n"
        << "keyframes: " << bundle.map.keyframes.size() << "\n"
        << "points:    " << bundle.map.points.size() << "\n"
        << "marks:     " << bundle.marks.size() << "\n";
    for (const auto& mark : bundle.marks) {
        out << "  " << mark.name << "  " << mark.position.x() << " " << mark.position.y() << " "
            << mark.position.z() << "\n";
    }
    if (aligned) {
        const auto& plan = aligned->plan;
        out << "plan:      " << plan.width * plan.resolution << " x "
            << plan.height * plan.resolution << " m, 1 map unit is " << aligned->alignment.scale
            << " m\n";
    }
    return 0;
}

}  // namespace slam::cli
