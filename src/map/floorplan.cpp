#include "slam/map/floorplan.hpp"

#include <nlohmann/json.hpp>

#include <Eigen/Eigenvalues>

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/file.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <complex>
#include <cstring>
#include <fstream>

namespace slam {
namespace {

using nlohmann::json;
namespace fs = std::filesystem;

constexpr int kFormatVersion = 1;
constexpr int kMaxSide = 20000;

class MapLock {
public:
    MapLock(const fs::path& dir, int operation) {
        fd_ = open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (fd_ < 0) throw Error("cannot open map " + dir.string() + ": " + std::strerror(errno));
        int result;
        do {
            result = flock(fd_, operation);
        } while (result != 0 && errno == EINTR);
        if (result != 0) {
            const std::string message = std::strerror(errno);
            close(fd_);
            throw Error("cannot lock map " + dir.string() + ": " + message);
        }
    }
    ~MapLock() { close(fd_); }
    MapLock(const MapLock&) = delete;
    MapLock& operator=(const MapLock&) = delete;

private:
    int fd_;
};

class PlanStaging {
public:
    explicit PlanStaging(const fs::path& mapDir) {
        auto pattern = (mapDir / ".floorplan-XXXXXX").string();
        if (!mkdtemp(pattern.data())) throw Error("cannot stage floor plan in " + mapDir.string());
        path_ = pattern;
        try {
            fs::create_directory(path_ / "plan");
        } catch (...) {
            std::error_code ec;
            fs::remove_all(path_, ec);
            throw;
        }
    }
    ~PlanStaging() {
        std::error_code ec;
        fs::remove_all(path_, ec);
    }
    const fs::path& path() const { return path_; }
    PlanStaging(const PlanStaging&) = delete;
    PlanStaging& operator=(const PlanStaging&) = delete;

private:
    fs::path path_;
};

/// Up direction in the map frame.
Eigen::Vector3d estimateUp(const MapSnapshot& map) {
    Eigen::Vector3d down = Eigen::Vector3d::Zero();
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto& kf : map.keyframes) {
        down += kf.pose.linear().col(1);
        mean += kf.pose.translation();
    }
    const auto count = static_cast<double>(map.keyframes.size());
    if (down.norm() < 0.5 * count) {
        throw Error("align: the camera was not held level, so the floor direction is unknown");
    }
    const Eigen::Vector3d up = -down.normalized();
    mean /= count;

    // A route on a flat floor gives the floor itself, which also corrects a tilted camera mount.
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto& kf : map.keyframes) {
        const Eigen::Vector3d d = kf.pose.translation() - mean;
        covariance += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    const double thickness = std::sqrt(std::max(0.0, solver.eigenvalues()(0)));
    const double breadth = std::sqrt(std::max(0.0, solver.eigenvalues()(1)));
    const double length = std::sqrt(std::max(0.0, solver.eigenvalues()(2)));
    Eigen::Vector3d normal = solver.eigenvectors().col(0);
    if (normal.dot(up) < 0) normal = -normal;
    // An almost straight route says nothing about the slope to its sides.
    const bool flat = breadth > 0.1 * length && thickness < 0.1 * breadth;
    constexpr double kCosMaxTilt = 0.85;  // about 30 degrees
    return flat && normal.dot(up) > kCosMaxTilt ? normal : up;
}

const Mark& findMark(const std::vector<Mark>& marks, const std::string& name) {
    const auto found = std::find_if(marks.begin(), marks.end(),
                                    [&](const Mark& mark) { return mark.name == name; });
    if (found == marks.end()) throw Error("align: the map has no mark named '" + name + "'");
    return *found;
}

void writePgm(const fs::path& file, const FloorPlan& plan) {
    std::ofstream out(file, std::ios::binary);
    out << "P5\n" << std::to_string(plan.width) << ' ' << std::to_string(plan.height) << "\n255\n";
    out.write(reinterpret_cast<const char*>(plan.pixels.data()),
              static_cast<std::streamsize>(plan.pixels.size()));
    out.close();
    if (!out) throw Error("cannot write " + file.string());
}

/// Reads the files written by writePgm.
void readPgm(const fs::path& file, FloorPlan& plan) {
    std::ifstream in(file, std::ios::binary);
    std::string magic;
    int depth = 0;
    if (!(in >> magic >> plan.width >> plan.height >> depth) || magic != "P5" || depth != 255 ||
        plan.width <= 0 || plan.height <= 0 || plan.width > kMaxSide || plan.height > kMaxSide) {
        throw Error("invalid floor plan image " + file.string());
    }
    in.get();
    plan.pixels.resize(static_cast<std::size_t>(plan.width) * static_cast<std::size_t>(plan.height));
    in.read(reinterpret_cast<char*>(plan.pixels.data()),
            static_cast<std::streamsize>(plan.pixels.size()));
    if (!in) throw Error("truncated floor plan image " + file.string());
}

}  // namespace

void FloorPlan::validate() const {
    if (width <= 0 || height <= 0 || width > kMaxSide || height > kMaxSide) {
        throw Error("floor plan: sides must be 1 to " + std::to_string(kMaxSide) + " pixels");
    }
    if (!std::isfinite(resolution) || !(resolution > 0)) {
        throw Error("floor plan: resolution must be finite and positive");
    }
    if (pixels.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height)) {
        throw Error("floor plan: wrong number of pixels");
    }
}

Eigen::Vector2d FloorPlan::worldFromPixel(const Eigen::Vector2d& pixel) const {
    return {(pixel.x() + 0.5) * resolution, (height - pixel.y() - 0.5) * resolution};
}

Eigen::Vector2d FloorPlan::pixelFromWorld(const Eigen::Vector2d& world) const {
    return {world.x() / resolution - 0.5, height - world.y() / resolution - 0.5};
}

void Alignment::validate() const {
    if (!std::isfinite(scale) || !(scale > 0)) throw Error("alignment: invalid scale");
    if (!translation.allFinite()) throw Error("alignment: invalid position");
    if (!rotation.allFinite() || !rotation.isUnitary(1e-6) || rotation.determinant() < 0) {
        throw Error("alignment: invalid rotation");
    }
}

Eigen::Vector3d Alignment::toWorld(const Eigen::Vector3d& mapPoint) const {
    return scale * (rotation * mapPoint) + translation;
}

Pose2d Alignment::toWorld(const Pose& cameraPose) const {
    const Eigen::Vector3d position = toWorld(Eigen::Vector3d(cameraPose.translation()));
    const Eigen::Vector3d forward = rotation * cameraPose.linear().col(2);
    return {position.x(), position.y(), std::atan2(forward.y(), forward.x())};
}

Alignment alignToPlan(const MapSnapshot& map, const std::vector<Mark>& marks,
                      const std::vector<PlanPoint>& points, bool metricScale) {
    if (map.keyframes.empty()) throw Error("align: the map is empty");
    if (points.size() < 2) throw Error("align: at least two marks are needed");

    Eigen::Matrix3d level;  // rotates the map so that z is up
    const Eigen::Vector3d up = estimateUp(map);
    const Eigen::Vector3d side = up.unitOrthogonal();
    level.row(0) = side;
    level.row(1) = up.cross(side);
    level.row(2) = up;

    // In the plane, a complex factor is a rotation with scale.
    using Complex = std::complex<double>;
    std::vector<Complex> from, to;
    Complex fromMean = 0, toMean = 0;
    for (const auto& point : points) {
        const Eigen::Vector3d p = level * findMark(marks, point.name).position;
        from.emplace_back(p.x(), p.y());
        to.emplace_back(point.position.x(), point.position.y());
        fromMean += from.back();
        toMean += to.back();
    }
    const auto count = static_cast<double>(points.size());
    fromMean /= count;
    toMean /= count;

    Complex product = 0;
    double fromSpread = 0;
    for (std::size_t i = 0; i < from.size(); ++i) {
        product += std::conj(from[i] - fromMean) * (to[i] - toMean);
        fromSpread += std::norm(from[i] - fromMean);
    }
    double extent = 0, height = 0;
    for (const auto& kf : map.keyframes) {
        const Eigen::Vector3d p = level * kf.pose.translation();
        extent = std::max(extent, std::abs(Complex(p.x(), p.y()) - fromMean));
        height += p.z() / static_cast<double>(map.keyframes.size());
    }
    if (std::sqrt(fromSpread) <= 0.01 * extent || !(std::abs(product) > 0)) {
        throw Error("align: the marks are too close together");
    }

    Alignment result;
    result.scale = metricScale ? 1.0 : std::abs(product) / fromSpread;
    const Complex turn = product / std::abs(product);
    Eigen::Matrix3d yaw = Eigen::Matrix3d::Identity();
    yaw.topLeftCorner<2, 2>() << turn.real(), -turn.imag(), turn.imag(), turn.real();
    result.rotation = yaw * level;
    const Complex shift = toMean - result.scale * turn * fromMean;
    result.translation = Eigen::Vector3d(shift.real(), shift.imag(), -result.scale * height);
    result.points = points;
    return result;
}

std::vector<double> alignmentErrors(const Alignment& alignment, const std::vector<Mark>& marks) {
    std::vector<double> errors;
    for (const auto& point : alignment.points) {
        const Eigen::Vector3d p = alignment.toWorld(findMark(marks, point.name).position);
        errors.push_back((p.head<2>() - point.position).norm());
    }
    return errors;
}

void AlignedPlan::save(const fs::path& mapDir) const {
    plan.validate();
    alignment.validate();
    if (!fs::exists(mapDir / "manifest.json")) throw Error(mapDir.string() + " is not a map");

    json points = json::array();
    for (const auto& point : alignment.points) {
        points.push_back(
            {{"name", point.name}, {"position", {point.position.x(), point.position.y()}}});
    }
    const Eigen::Quaterniond q(alignment.rotation);
    const auto& t = alignment.translation;
    const json description{{"format_version", kFormatVersion},
                           {"resolution", plan.resolution},
                           {"world_from_map",
                            {{"scale", alignment.scale},
                             {"orientation_xyzw", {q.x(), q.y(), q.z(), q.w()}},
                             {"position", {t.x(), t.y(), t.z()}}}},
                           {"points", points}};

    const PlanStaging temporary(mapDir);
    const auto staging = temporary.path() / "plan";
    writePgm(staging / "plan.pgm", plan);
    std::ofstream out(staging / "floorplan.json");
    out << description.dump(2) << '\n';
    out.close();
    if (!out) throw Error("cannot write " + (staging / "floorplan.json").string());
    const auto target = mapDir / "floorplan";
    const MapLock lock(mapDir, LOCK_EX);
    if (!fs::exists(target)) {
        if (renameat2(AT_FDCWD, staging.c_str(), AT_FDCWD, target.c_str(), RENAME_NOREPLACE) != 0) {
            throw Error("cannot publish " + target.string() + ": " + std::strerror(errno));
        }
        return;
    }
    if (renameat2(AT_FDCWD, staging.c_str(), AT_FDCWD, target.c_str(), RENAME_EXCHANGE) != 0) {
        throw Error("cannot replace " + target.string() + ": " + std::strerror(errno));
    }
}

std::optional<AlignedPlan> AlignedPlan::load(const fs::path& mapDir) {
    const auto dir = mapDir / "floorplan";
    if (!fs::exists(mapDir)) return std::nullopt;
    const MapLock lock(mapDir, LOCK_SH);
    if (!fs::exists(dir)) return std::nullopt;
    std::ifstream in(dir / "floorplan.json");
    if (!in) throw Error("cannot read " + (dir / "floorplan.json").string());

    AlignedPlan result;
    try {
        const auto j = json::parse(in);
        const auto& version = j.at("format_version");
        if (!version.is_number_integer() || version != kFormatVersion) {
            throw Error("unsupported floor plan format version " + version.dump());
        }
        result.plan.resolution = j.at("resolution").get<double>();
        const auto& transform = j.at("world_from_map");
        const auto& q = transform.at("orientation_xyzw");
        const auto& t = transform.at("position");
        auto& alignment = result.alignment;
        alignment.scale = transform.at("scale").get<double>();
        const Eigen::Quaterniond rotation(q.at(3).get<double>(), q.at(0).get<double>(),
                                          q.at(1).get<double>(), q.at(2).get<double>());
        if (!(std::abs(rotation.norm() - 1) < 1e-3)) {
            throw Error("invalid rotation in " + dir.string());
        }
        alignment.rotation = rotation.normalized().toRotationMatrix();
        alignment.translation =
            Eigen::Vector3d(t.at(0).get<double>(), t.at(1).get<double>(), t.at(2).get<double>());
        for (const auto& point : j.at("points")) {
            const auto& p = point.at("position");
            alignment.points.push_back({point.at("name").get<std::string>(),
                                        {p.at(0).get<double>(), p.at(1).get<double>()}});
        }
        alignment.validate();
    } catch (const json::exception& e) {
        throw Error("invalid floor plan in " + dir.string() + ": " + e.what());
    }
    readPgm(dir / "plan.pgm", result.plan);
    result.plan.validate();
    return result;
}

}  // namespace slam
