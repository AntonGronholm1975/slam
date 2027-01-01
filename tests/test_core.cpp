#include "slam/core/plugin.hpp"
#include "slam/map/bundle.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <locale>
#include <thread>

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

TEST(Camera, RejectsNonFiniteValues) {
    auto c = camera();
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    c.fx = inf;
    EXPECT_THROW(c.validate(), slam::Error);
    c = camera();
    c.fy = inf;
    EXPECT_THROW(c.validate(), slam::Error);
    c = camera();
    c.fps = inf;
    EXPECT_THROW(c.validate(), slam::Error);
    c = camera();
    c.distortion = {0, 0, nan, 0};
    EXPECT_THROW(c.validate(), slam::Error);
}

TEST(Camera, ReportsCloseFailure) {
    if (fs::exists("/dev/full")) {
        EXPECT_THROW(camera().save("/dev/full"), slam::Error);
    }
}

TEST(Plugin, ReportsMissingAndForeignLibraries) {
    EXPECT_THROW(slam::loadEngineByName("does-not-exist"), slam::Error);
    EXPECT_THROW(slam::loadEngine("libm.so.6"), slam::Error);
}

TEST(Plugin, LoadsBareLocalFileAndSkipsInvalidSearchDirectories) {
    const auto dir = tempDir("plugins");
    fs::create_directories(dir);
    const auto local = dir / "libslam_engine_fake.so";
    fs::create_symlink(FAKE_ENGINE_PATH, local);
    const auto previous = fs::current_path();
    fs::current_path(dir);
    EXPECT_NO_THROW(slam::loadEngine(local.filename()));
    fs::current_path(previous);

    const char* old = std::getenv("SLAM_PLUGIN_PATH");
    const std::string saved = old ? old : "";
    const bool hadOld = old != nullptr;
    const auto path = (local / "not-a-directory").string() + ":" + dir.string();
    setenv("SLAM_PLUGIN_PATH", path.c_str(), 1);
    EXPECT_NO_THROW(slam::loadEngineByName("fake"));
    EXPECT_THROW(slam::loadEngineByName("missing"), slam::Error);
    if (hadOld) setenv("SLAM_PLUGIN_PATH", saved.c_str(), 1);
    else unsetenv("SLAM_PLUGIN_PATH");
}

TEST(Plugin, FakeEngineScansPixelBytesButNotPadding) {
    auto engine = slam::loadEngine(FAKE_ENGINE_PATH);
    slam::EngineConfig config;
    config.camera = camera();
    engine->start(config);
    const std::vector<std::uint8_t> rgb{0, 0, 255, 0};
    slam::Frame frame;
    frame.image = {rgb.data(), 1, 1, 4, slam::PixelFormat::Rgb8};
    EXPECT_EQ(engine->process(frame).state, slam::TrackingState::Tracking);
    const std::vector<std::uint8_t> black{0, 0, 0, 255};
    frame.image.data = black.data();
    EXPECT_EQ(engine->process(frame).state, slam::TrackingState::Lost);
    const std::vector<std::uint8_t> depth{0, 1};
    frame.image = {depth.data(), 1, 1, 2, slam::PixelFormat::Depth16};
    EXPECT_EQ(engine->process(frame).state, slam::TrackingState::Tracking);
    engine->stop();
}

TEST(Plugin, FakeEngineReportsCloseFailure) {
    if (!fs::exists("/dev/full")) return;
    const auto dir = tempDir("fake_close");
    fs::create_directories(dir);
    fs::create_symlink("/dev/full", dir / "fake.map");
    auto engine = slam::loadEngine(FAKE_ENGINE_PATH);
    EXPECT_THROW(engine->saveMap(dir), slam::Error);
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
    slam::MapBundle bundle;
    bundle.camera = camera();
    bundle.save(dir);
    std::ifstream in(dir / "manifest.json");
    const std::string manifest((std::istreambuf_iterator<char>(in)), {});
    const std::string original = "\"format_version\": 1";
    const auto offset = manifest.find(original);
    ASSERT_NE(offset, std::string::npos);
    for (const char* version : {"99", "1.5", "1.0", "18446744073709551615", "\"1\""}) {
        std::string modified = manifest;
        modified.replace(offset, original.size(), std::string("\"format_version\": ") + version);
        std::ofstream(dir / "manifest.json") << modified;
        EXPECT_THROW(slam::MapBundle::load(dir), slam::Error);
    }
}

TEST(Bundle, ValidatesCameraAndRefusesOverwrite) {
    const auto dir = tempDir("safe_save");
    slam::MapBundle bundle;
    EXPECT_THROW(bundle.save(dir), slam::Error);
    EXPECT_FALSE(fs::exists(dir));
    bundle.camera = camera();
    fs::create_directories(slam::MapBundle::engineDir(dir));
    std::ofstream(slam::MapBundle::engineDir(dir) / "fake.map") << "engine";
    bundle.map.points = {{1, 2, 3}};
    bundle.save(dir);
    bundle.map.points = {{4, 5, 6}};
    EXPECT_THROW(bundle.save(dir), slam::Error);
    EXPECT_EQ(slam::MapBundle::load(dir).map.points.at(0), Eigen::Vector3d(1, 2, 3));
}

namespace {
class CommaDecimal : public std::numpunct<char> {
    char do_decimal_point() const override { return ','; }
};
}

TEST(Bundle, PointsUseClassicLocale) {
    const auto dir = tempDir("locale");
    slam::MapBundle bundle;
    bundle.camera = camera();
    bundle.map.points = {{1.5, 2.25, 3.75}};
    const auto old = std::locale();
    std::locale::global(std::locale(old, new CommaDecimal));
    bundle.save(dir);
    const auto loaded = slam::MapBundle::load(dir);
    std::locale::global(old);
    EXPECT_EQ(loaded.map.points.at(0), bundle.map.points.at(0));
    std::ifstream file(dir / "points.ply");
    const std::string text((std::istreambuf_iterator<char>(file)), {});
    EXPECT_NE(text.find("1.5 2.25 3.75"), std::string::npos);
}

TEST(Bundle, RejectsInvalidPointHeaders) {
    const auto dir = tempDir("bad_ply");
    slam::MapBundle bundle;
    bundle.camera = camera();
    bundle.save(dir);
    for (const char* text : {
             "end_header\n",
             "ply\nformat binary_little_endian 1.0\nelement vertex 0\nproperty double x\nproperty double y\nproperty double z\nend_header\n",
             "ply\nformat ascii 1.0\nelement vertex -1\nproperty double x\nproperty double y\nproperty double z\nend_header\n",
             "ply\nformat ascii 1.0\nelement vertex 99999999999999999999999999\nproperty double x\nproperty double y\nproperty double z\nend_header\n",
             "ply\nformat ascii 1.0\nelement vertex 0\nproperty double z\nproperty double y\nproperty double x\nend_header\n",
             "ply\nformat ascii 1.0\nelement vertex 1\nproperty double x\nproperty double y\nproperty double z\nend_header\n1 2\n"}) {
        std::ofstream(dir / "points.ply") << text;
        EXPECT_THROW(slam::MapBundle::load(dir), slam::Error);
    }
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

TEST(Marks, AppliesScaleCorrectionAndFallsBackForOneAnchor) {
    slam::MapSnapshot now;
    now.keyframes = {{1, 0, slam::Pose::Identity()}, {2, 0, slam::Pose::Identity()}};
    now.keyframes[1].pose.translation().x() = 1;
    slam::Pose pose = slam::Pose::Identity();
    pose.translation().x() = 0.1;
    slam::MarkRecorder recorder;
    recorder.add("mark", pose, now);
    auto corrected = now;
    corrected.keyframes[1].pose.translation().x() = 2;
    EXPECT_TRUE(recorder.resolve(corrected).at(0).position.isApprox(Eigen::Vector3d(0.2, 0, 0)));
    corrected.keyframes.pop_back();
    EXPECT_TRUE(recorder.resolve(corrected).at(0).position.isApprox(Eigen::Vector3d(0.1, 0, 0)));
}

TEST(Marks, SurviveHeavyKeyframeCulling) {
    slam::MapSnapshot now;
    for (int i = 0; i < 20; ++i) {
        slam::Keyframe kf{static_cast<std::uint64_t>(i), i, slam::Pose::Identity()};
        kf.pose.translation().x() = 0.1 * i;
        now.keyframes.push_back(kf);
    }
    slam::MarkRecorder recorder;
    recorder.add("start", slam::Pose::Identity(), now);
    now.keyframes.erase(now.keyframes.begin(), now.keyframes.begin() + 15);
    EXPECT_TRUE(recorder.resolve(now).at(0).position.isZero(1e-12));
}

TEST(Camera, RejectsSizesThatAreNotWholeNumbers) {
    for (const char* width : {"640.5", "4294967936", "-640", "\"640\""}) {
        const std::string text = std::string("{\"width\": ") + width +
                                 ", \"height\": 480, \"fx\": 1, \"fy\": 1, \"cx\": 1, \"cy\": 1}";
        EXPECT_THROW(slam::CameraModel::fromJson(text), slam::Error) << width;
    }
}

TEST(Camera, InvalidModelDoesNotReplaceAFile) {
    const auto dir = tempDir("camera_save");
    fs::create_directories(dir);
    camera().save(dir / "camera.json");
    EXPECT_THROW(slam::CameraModel().save(dir / "camera.json"), slam::Error);
    EXPECT_EQ(slam::CameraModel::load(dir / "camera.json").width, 4);
}

TEST(Plugin, NameCanBeALibraryFile) {
    const auto dir = tempDir("plugin_file");
    fs::create_directories(dir);
    fs::create_symlink(FAKE_ENGINE_PATH, dir / "other.so");
    const auto previous = fs::current_path();
    fs::current_path(dir);
    EXPECT_NO_THROW(slam::loadEngineByName("other.so"));
    fs::create_symlink(FAKE_ENGINE_PATH, dir / "other.so.1");
    EXPECT_NO_THROW(slam::loadEngineByName("other.so.1"));
    fs::current_path(previous);
}

TEST(Plugin, FakeEngineRejectsInvalidImageSizes) {
    auto engine = slam::loadEngine(FAKE_ENGINE_PATH);
    slam::EngineConfig config;
    config.camera = camera();
    engine->start(config);
    const std::vector<std::uint8_t> pixels(16);
    slam::Frame frame;
    frame.image = {pixels.data(), -4, 4, 4, slam::PixelFormat::Gray8};
    EXPECT_THROW(engine->process(frame), slam::Error);
    frame.image = {pixels.data(), 4, 4, 4, slam::PixelFormat::Rgb8};  // rows need 12 bytes
    EXPECT_THROW(engine->process(frame), slam::Error);
}

TEST(Bundle, FailedSaveCanBeRepeated) {
    const auto dir = tempDir("retry");
    slam::MapBundle bundle;
    bundle.camera = camera();
    bundle.marks = {{"door", {std::nan(""), 0, 0}}};
    EXPECT_THROW(bundle.save(dir), slam::Error);
    bundle.marks.clear();
    bundle.map.points = {{0, 0, std::numeric_limits<double>::infinity()}};
    EXPECT_THROW(bundle.save(dir), slam::Error);
    bundle.map.points.clear();
    fs::create_directories(dir);
    fs::create_symlink("/dev/full", dir / "manifest.json.partial");
    EXPECT_THROW(bundle.save(dir), slam::Error);
    fs::remove(dir / "manifest.json.partial");
    bundle.save(dir);
    EXPECT_NO_THROW(slam::MapBundle::load(dir));
}

TEST(Bundle, OnlyOneOfSeveralSavesSucceeds) {
    const auto dir = tempDir("race");
    std::atomic<int> saved{0};
    std::vector<std::thread> threads;
    for (int i = 0; i < 8; ++i) {
        threads.emplace_back([&, i] {
            slam::MapBundle bundle;
            bundle.camera = camera();
            bundle.engine = std::to_string(i);
            bundle.map.points.assign(2000, Eigen::Vector3d::Constant(i));
            try {
                bundle.save(dir);
                ++saved;
            } catch (const slam::Error&) {
            }
        });
    }
    for (auto& thread : threads) thread.join();
    EXPECT_EQ(saved, 1);
    const auto loaded = slam::MapBundle::load(dir);
    EXPECT_EQ(std::to_string(static_cast<int>(loaded.map.points.back().x())), loaded.engine);
}

TEST(Bundle, RejectsInvalidKeyframeNumbers) {
    const auto dir = tempDir("numbers");
    slam::MapBundle bundle;
    bundle.camera = camera();
    bundle.save(dir);
    const std::string rest = ", \"position\": [0, 0, 0], \"orientation_xyzw\": [0, 0, 0, 1]}]";
    const auto load = [&](const std::string& id, const std::string& time) {
        std::ofstream(dir / "keyframes.json") << "[{\"id\": " + id + ", \"time_ns\": " + time + rest;
        return slam::MapBundle::load(dir);
    };
    EXPECT_EQ(load("7", "-5").map.keyframes.at(0).time, -5);
    EXPECT_THROW(load("-1", "0"), slam::Error);
    EXPECT_THROW(load("1.5", "0"), slam::Error);
    EXPECT_THROW(load("1", "0.5"), slam::Error);
    EXPECT_THROW(load("1", "18446744073709551615"), slam::Error);
}
