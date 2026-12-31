#include "slam/map/bundle.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <fstream>
#include <limits>

namespace slam {
namespace {

using nlohmann::json;
namespace fs = std::filesystem;

json toJson(const Eigen::Vector3d& v) { return {v.x(), v.y(), v.z()}; }

Eigen::Vector3d vectorFromJson(const json& j) {
    return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}

void writeFile(const fs::path& file, const std::string& text) {
    std::ofstream out(file);
    out << text;
    out.close();
    if (!out) throw Error("cannot write " + file.string());
}

json readJson(const fs::path& file) {
    std::ifstream in(file);
    if (!in) throw Error("cannot read " + file.string());
    return json::parse(in);
}

void writePoints(const fs::path& file, const std::vector<Eigen::Vector3d>& points) {
    std::ofstream out(file);
    out << "ply\nformat ascii 1.0\nelement vertex " << points.size()
        << "\nproperty double x\nproperty double y\nproperty double z\nend_header\n";
    out.precision(std::numeric_limits<double>::max_digits10);
    for (const auto& p : points) out << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
    out.close();
    if (!out) throw Error("cannot write " + file.string());
}

std::vector<Eigen::Vector3d> readPoints(const fs::path& file) {
    std::ifstream in(file);
    std::size_t count = 0;
    std::string line;
    while (std::getline(in, line) && line != "end_header") {
        if (line.rfind("element vertex ", 0) == 0) count = std::stoul(line.substr(15));
    }
    if (!in) throw Error("invalid point file " + file.string());
    std::vector<Eigen::Vector3d> points;
    for (std::size_t i = 0; i < count; ++i) {
        Eigen::Vector3d p;
        if (!(in >> p.x() >> p.y() >> p.z())) throw Error("truncated point file " + file.string());
        points.push_back(p);
    }
    return points;
}

}  // namespace

void MapBundle::save(const fs::path& dir) const {
    fs::create_directories(engineDir(dir));

    json keyframes = json::array();
    for (const auto& kf : map.keyframes) {
        const Eigen::Quaterniond q(kf.pose.linear());
        keyframes.push_back({{"id", kf.id},
                             {"time_ns", kf.time},
                             {"position", toJson(kf.pose.translation())},
                             {"orientation_xyzw", {q.x(), q.y(), q.z(), q.w()}}});
    }
    writeFile(dir / "keyframes.json", keyframes.dump(1) + "\n");
    writePoints(dir / "points.ply", map.points);

    json markList = json::array();
    for (const auto& mark : marks) {
        markList.push_back({{"name", mark.name}, {"position", toJson(mark.position)}});
    }
    const json manifest{{"format_version", kFormatVersion},
                        {"engine", engine},
                        {"engine_version", engineVersion},
                        {"sensor_mode", toString(mode)},
                        {"camera", json::parse(camera.toJson())},
                        {"metric_scale", metricScale},
                        {"marks", markList}};
    // Written last: a directory without a manifest is not a map.
    writeFile(dir / "manifest.json", manifest.dump(2) + "\n");
}

MapBundle MapBundle::load(const fs::path& dir) {
    MapBundle bundle;
    try {
        const auto manifest = readJson(dir / "manifest.json");
        const int version = manifest.at("format_version").get<int>();
        if (version != kFormatVersion) {
            throw Error("unsupported map format version " + std::to_string(version));
        }
        bundle.engine = manifest.at("engine").get<std::string>();
        bundle.engineVersion = manifest.value("engine_version", std::string());
        bundle.mode = sensorModeFromString(manifest.at("sensor_mode").get<std::string>());
        bundle.camera = CameraModel::fromJson(manifest.at("camera").dump());
        bundle.metricScale = manifest.value("metric_scale", false);
        for (const auto& mark : manifest.value("marks", json::array())) {
            bundle.marks.push_back(
                {mark.at("name").get<std::string>(), vectorFromJson(mark.at("position"))});
        }
        for (const auto& j : readJson(dir / "keyframes.json")) {
            const auto& q = j.at("orientation_xyzw");
            Keyframe kf;
            kf.id = j.at("id").get<std::uint64_t>();
            kf.time = j.at("time_ns").get<Timestamp>();
            kf.pose = Eigen::Translation3d(vectorFromJson(j.at("position"))) *
                      Eigen::Quaterniond(q.at(3).get<double>(), q.at(0).get<double>(),
                                         q.at(1).get<double>(), q.at(2).get<double>())
                          .normalized();
            bundle.map.keyframes.push_back(kf);
        }
    } catch (const json::exception& e) {
        throw Error("invalid map in " + dir.string() + ": " + e.what());
    }
    bundle.map.points = readPoints(dir / "points.ply");
    return bundle;
}

void MarkRecorder::add(const std::string& name, const Pose& cameraPose, const MapSnapshot& now) {
    constexpr std::size_t kAnchors = 5;  // engines cull redundant keyframes
    if (now.keyframes.empty()) throw Error("cannot mark: the map has no keyframes yet");

    auto nearest = now.keyframes;
    const auto count = std::min(kAnchors, nearest.size());
    const Eigen::Vector3d position = cameraPose.translation();
    std::partial_sort(nearest.begin(), nearest.begin() + count, nearest.end(),
                      [&](const Keyframe& a, const Keyframe& b) {
                          return (a.pose.translation() - position).squaredNorm() <
                                 (b.pose.translation() - position).squaredNorm();
                      });
    Pending mark{name, {}};
    for (std::size_t i = 0; i < count; ++i) {
        mark.anchors.push_back({nearest[i].id, nearest[i].pose.inverse() * position});
    }
    pending_.push_back(std::move(mark));
}

std::vector<Mark> MarkRecorder::resolve(const MapSnapshot& final) const {
    std::vector<Mark> marks;
    for (const auto& pending : pending_) {
        bool found = false;
        for (const auto& anchor : pending.anchors) {
            const auto kf = std::find_if(final.keyframes.begin(), final.keyframes.end(),
                                         [&](const Keyframe& k) { return k.id == anchor.keyframe; });
            if (kf == final.keyframes.end()) continue;
            marks.push_back({pending.name, kf->pose * anchor.offset});
            found = true;
            break;
        }
        if (!found) throw Error("mark '" + pending.name + "' is no longer part of the map");
    }
    return marks;
}

}  // namespace slam
