#include "slam/core/plugin.hpp"
#include "slam/map/bundle.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>

namespace fs = std::filesystem;

namespace {

fs::path tempDir(const std::string& name) {
    const auto dir = fs::temp_directory_path() / ("slam_test_" + name);
    fs::remove_all(dir);
    return dir;
}

slam::CameraModel camera() {
    slam::CameraModel c;
    c.width = 4;
    c.height = 4;
    c.fx = c.fy = 100;
    c.cx = c.cy = 2;
    return c;
}

}  // namespace

TEST(Camera, RejectsInvalidInput) {
    EXPECT_THROW(slam::CameraModel::fromJson("{}"), slam::Error);
    EXPECT_THROW(slam::CameraModel::fromJson("not json"), slam::Error);
    auto c = camera();
    c.distortion = {0.1, 0.2};
    EXPECT_THROW(slam::CameraModel::fromJson(c.toJson()), slam::Error);
}

TEST(Plugin, ReportsMissingAndForeignLibraries) {
    EXPECT_THROW(slam::loadEngineByName("does-not-exist"), slam::Error);
    EXPECT_THROW(slam::loadEngine("libm.so.6"), slam::Error);
}

TEST(Plugin, SavedMapCanBeLocalizedAgainstWithoutGrowing) {
    const auto dir = tempDir("roundtrip");
    const std::vector<std::uint8_t> pixels(16, 128);
    slam::Frame frame;
    frame.image = {pixels.data(), 4, 4, 4, slam::PixelFormat::Gray8};

    slam::EngineConfig config;
    config.camera = camera();
    auto engine = slam::loadEngine(FAKE_ENGINE_PATH);
    engine->start(config);
    for (int i = 0; i < 20; ++i) engine->process(frame);
    fs::create_directories(slam::MapBundle::engineDir(dir));
    engine->saveMap(slam::MapBundle::engineDir(dir));
    engine->stop();

    config.loadMapDir = slam::MapBundle::engineDir(dir);
    config.localizationOnly = true;
    engine->start(config);
    for (int i = 0; i < 40; ++i) engine->process(frame);
    EXPECT_EQ(engine->snapshot().keyframes.size(), 4u);
}

TEST(Bundle, RoundTripPreservesData) {
    const auto dir = tempDir("bundle");
    slam::MapBundle bundle;
    bundle.engine = "fake";
    bundle.camera = camera();
    bundle.marks = {{"door", {1, 2, 3}}};
    slam::Keyframe kf{7, 42, slam::Pose::Identity()};
    kf.pose = Eigen::Translation3d(0.5, -1, 2) * Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY());
    bundle.map.keyframes = {kf};
    bundle.map.points = {{0.125, 1.0 / 3.0, -4}};
    bundle.save(dir);

    const auto loaded = slam::MapBundle::load(dir);
    EXPECT_EQ(loaded.marks.at(0).name, "door");
    EXPECT_EQ(loaded.map.keyframes.at(0).id, 7u);
    EXPECT_TRUE(loaded.map.keyframes.at(0).pose.isApprox(kf.pose, 1e-12));
    EXPECT_EQ(loaded.map.points.at(0), bundle.map.points.at(0));
}

TEST(Bundle, RejectsUnknownFormatVersion) {
    const auto dir = tempDir("version");
    fs::create_directories(dir);
    std::ofstream(dir / "manifest.json") << R"({"format_version": 99})";
    EXPECT_THROW(slam::MapBundle::load(dir), slam::Error);
}

TEST(Marks, FollowMapCorrectionsAndSurviveKeyframeCulling) {
    slam::MapSnapshot now;
    for (int i = 0; i < 3; ++i) {
        slam::Keyframe kf{static_cast<std::uint64_t>(i), i, slam::Pose::Identity()};
        kf.pose.translation().x() = i;
        now.keyframes.push_back(kf);
    }
    slam::Pose camera = slam::Pose::Identity();
    camera.translation() = Eigen::Vector3d(0.1, 0, 0);
    slam::MarkRecorder recorder;
    recorder.add("start", camera, now);

    auto corrected = now;
    corrected.keyframes.erase(corrected.keyframes.begin());  // the nearest one is culled
    for (auto& kf : corrected.keyframes) kf.pose.translation().y() += 5;
    const auto marks = recorder.resolve(corrected);
    EXPECT_TRUE(marks.at(0).position.isApprox(Eigen::Vector3d(0.1, 5, 0)));

    EXPECT_THROW(recorder.resolve({}), slam::Error);
}
