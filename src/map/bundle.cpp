#include "slam/map/bundle.hpp"

#include "map_lock.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <charconv>
#include <fstream>
#include <limits>
#include <locale>

namespace slam {
namespace {

using nlohmann::json;
namespace fs = std::filesystem;

json toJson(const Eigen::Vector3d& v) { return {v.x(), v.y(), v.z()}; }

Eigen::Vector3d vectorFromJson(const json& j) {
    return {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}

/// The JSON library itself would silently convert fractions and negative values.
std::uint64_t idFromJson(const json& j) {
    if (!j.is_number_unsigned()) throw Error("invalid keyframe id " + j.dump());
    return j.get<std::uint64_t>();
}

Timestamp timeFromJson(const json& j) {
    if (!j.is_number_integer() ||
        (j.is_number_unsigned() &&
         j.get<std::uint64_t>() > static_cast<std::uint64_t>(std::numeric_limits<Timestamp>::max()))) {
        throw Error("invalid keyframe time " + j.dump());
    }
    return j.get<Timestamp>();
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
    out.imbue(std::locale::classic());
    out << "ply\nformat ascii 1.0\nelement vertex " << points.size()
        << "\nproperty double x\nproperty double y\nproperty double z\nend_header\n";
    out.precision(std::numeric_limits<double>::max_digits10);
    for (const auto& p : points) out << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
    out.close();
    if (!out) throw Error("cannot write " + file.string());
}

std::vector<Eigen::Vector3d> readPoints(const fs::path& file) {
    std::ifstream in(file);
    in.imbue(std::locale::classic());
    std::size_t count = 0;
    std::string line;
    const auto invalid = [&] { throw Error("invalid point file " + file.string()); };
    if (!std::getline(in, line) || line != "ply") invalid();
    if (!std::getline(in, line) || line != "format ascii 1.0") invalid();
    if (!std::getline(in, line) || line.rfind("element vertex ", 0) != 0) invalid();
    const char* first = line.data() + 15;
    const char* last = line.data() + line.size();
    const auto parsed = std::from_chars(first, last, count);
    if (parsed.ec != std::errc{} || parsed.ptr != last) invalid();
    for (const char* expected : {"property double x", "property double y", "property double z",
                                 "end_header"}) {
        if (!std::getline(in, line) || line != expected) invalid();
    }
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
    camera.validate();
    for (const auto& kf : map.keyframes) {
        if (!kf.pose.matrix().allFinite()) throw Error("map: invalid keyframe pose");
    }
    for (const auto& point : map.points) {
        if (!point.allFinite()) throw Error("map: invalid point");
    }
    for (const auto& mark : marks) {
        if (!mark.position.allFinite()) throw Error("map: invalid mark '" + mark.name + "'");
    }
    fs::create_directories(engineDir(dir));
    const detail::MapLock lock(dir, LOCK_EX);
    if (fs::exists(dir / "manifest.json")) throw Error("map already exists in " + dir.string());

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
    // Comes last and at once: a directory without a manifest is not a map, and can be saved to again.
    const auto partial = dir / "manifest.json.partial";
    writeFile(partial, manifest.dump(2) + "\n");
    fs::rename(partial, dir / "manifest.json");
}

MapBundle MapBundle::load(const fs::path& dir) {
    MapBundle bundle;
    try {
        const auto manifest = readJson(dir / "manifest.json");
        const auto& version = manifest.at("format_version");
        if (!version.is_number_integer() || version != kFormatVersion) {
            throw Error("unsupported map format version " + version.dump());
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
            kf.id = idFromJson(j.at("id"));
            kf.time = timeFromJson(j.at("time_ns"));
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
    constexpr std::size_t kAnchors = 40;  // engines cull most keyframes of a busy area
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
        mark.anchors.push_back(
            {nearest[i].id, nearest[i].pose.inverse() * position, nearest[i].pose.translation()});
    }
    pending_.push_back(std::move(mark));
}

std::vector<Mark> MarkRecorder::resolve(const MapSnapshot& final) const {
    std::vector<Mark> marks;
    for (const auto& pending : pending_) {
        constexpr std::size_t kUsed = 5;  // the closest ones, as corrections differ along the route
        std::vector<std::pair<const Anchor*, const Keyframe*>> surviving;
        for (const auto& anchor : pending.anchors) {
            if (surviving.size() == kUsed) break;
            const auto kf = std::find_if(final.keyframes.begin(), final.keyframes.end(),
                                         [&](const Keyframe& k) { return k.id == anchor.keyframe; });
            if (kf == final.keyframes.end()) continue;
            surviving.emplace_back(&anchor, &*kf);
        }
        if (surviving.empty()) throw Error("mark '" + pending.name + "' is no longer part of the map");
        double originalDistanceSquared = 0;
        double distanceProduct = 0;
        for (std::size_t i = 0; i < surviving.size(); ++i) {
            for (std::size_t j = i + 1; j < surviving.size(); ++j) {
                const double before = (surviving[i].first->position - surviving[j].first->position).norm();
                const double after = (surviving[i].second->pose.translation() -
                                      surviving[j].second->pose.translation()).norm();
                originalDistanceSquared += before * before;
                distanceProduct += before * after;
            }
        }
        const double scale = originalDistanceSquared > 0 ? distanceProduct / originalDistanceSquared : 1;
        marks.push_back({pending.name, surviving.front().second->pose *
                                           (scale * surviving.front().first->offset)});
    }
    return marks;
}

}  // namespace slam
