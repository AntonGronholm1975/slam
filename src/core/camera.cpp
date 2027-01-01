#include "slam/core/camera.hpp"
#include "slam/core/engine.hpp"

#include <nlohmann/json.hpp>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>

namespace slam {

void CameraModel::validate() const {
    if (width <= 0 || height <= 0) throw Error("camera: image size must be positive");
    if (!std::isfinite(fx) || !std::isfinite(fy) || !(fx > 0) || !(fy > 0))
        throw Error("camera: focal lengths must be finite and positive");
    if (!std::isfinite(fps) || !(fps > 0)) throw Error("camera: fps must be finite and positive");
    if (!std::isfinite(cx) || !std::isfinite(cy)) throw Error("camera: invalid principal point");
    const auto n = distortion.size();
    if (type == Type::Fisheye && n != 4) throw Error("camera: fisheye needs 4 distortion values");
    if (type == Type::Pinhole && n != 0 && n != 4 && n != 5)
        throw Error("camera: pinhole needs 0, 4 or 5 distortion values");
    for (double coefficient : distortion) {
        if (!std::isfinite(coefficient)) throw Error("camera: invalid distortion value");
    }
}

std::string CameraModel::toJson() const {
    const nlohmann::json j{{"model", type == Type::Fisheye ? "fisheye" : "pinhole"},
                           {"width", width},
                           {"height", height},
                           {"fps", fps},
                           {"fx", fx},
                           {"fy", fy},
                           {"cx", cx},
                           {"cy", cy},
                           {"distortion", distortion}};
    return j.dump(2);
}

namespace {

/// The JSON library itself would silently cut off fractions and large values.
int sizeFromJson(const nlohmann::json& j) {
    if (!j.is_number_unsigned() || j.get<std::uint64_t>() > std::numeric_limits<int>::max()) {
        throw Error("camera: width and height must be positive whole numbers");
    }
    return j.get<int>();
}

}  // namespace

CameraModel CameraModel::fromJson(const std::string& text) {
    CameraModel camera;
    try {
        const auto j = nlohmann::json::parse(text);
        const auto model = j.value("model", std::string("pinhole"));
        if (model == "fisheye") camera.type = Type::Fisheye;
        else if (model != "pinhole") throw Error("camera: unknown model '" + model + "'");
        camera.width = sizeFromJson(j.at("width"));
        camera.height = sizeFromJson(j.at("height"));
        camera.fps = j.value("fps", 30.0);
        camera.fx = j.at("fx").get<double>();
        camera.fy = j.at("fy").get<double>();
        camera.cx = j.at("cx").get<double>();
        camera.cy = j.at("cy").get<double>();
        camera.distortion = j.value("distortion", std::vector<double>{});
    } catch (const nlohmann::json::exception& e) {
        throw Error(std::string("camera: ") + e.what());
    }
    camera.validate();
    return camera;
}

CameraModel CameraModel::load(const std::filesystem::path& file) {
    std::ifstream in(file);
    if (!in) throw Error("cannot read " + file.string());
    std::ostringstream text;
    text << in.rdbuf();
    return fromJson(text.str());
}

void CameraModel::save(const std::filesystem::path& file) const {
    validate();  // before an existing file is overwritten
    std::ofstream out(file);
    out << toJson() << '\n';
    out.close();
    if (!out) throw Error("cannot write " + file.string());
}

const char* toString(SensorMode mode) {
    switch (mode) {
        case SensorMode::Monocular: return "mono";
        case SensorMode::MonocularInertial: return "mono-imu";
        case SensorMode::Rgbd: return "rgbd";
        case SensorMode::RgbdInertial: return "rgbd-imu";
    }
    return "unknown";
}

SensorMode sensorModeFromString(const std::string& name) {
    for (auto mode : {SensorMode::Monocular, SensorMode::MonocularInertial, SensorMode::Rgbd,
                      SensorMode::RgbdInertial}) {
        if (name == toString(mode)) return mode;
    }
    throw Error("unknown sensor mode '" + name + "'");
}

}  // namespace slam
