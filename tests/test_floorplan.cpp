#include "slam/map/floorplan.hpp"

#include <gtest/gtest.h>

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <fstream>

namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;

/// A drive around a room, known in the world frame and expressed in an arbitrary map frame.
struct Drive {
    double scale = 2.5;  // metres per map unit
    Eigen::Matrix3d worldFromMap =
        Eigen::AngleAxisd(2.0, Eigen::Vector3d(1, -2, 0.5).normalized()).toRotationMatrix();
    Eigen::Vector3d offset{4, -3, 7};
    slam::MapSnapshot map;

    explicit Drive(double cameraPitch) {
        for (int i = 0; i < 40; ++i) {
            const double a = 2 * kPi * i / 60;  // not a full loop, so the pitch does not cancel out
            const Eigen::Vector2d at(5 + 3 * std::cos(a), 4 + 2 * std::sin(a));
            map.keyframes.push_back(
                {static_cast<std::uint64_t>(i), i, camera(at, a, cameraPitch)});
        }
    }

    Eigen::Vector3d toMap(const Eigen::Vector3d& world) const {
        return worldFromMap.transpose() * (world - offset) / scale;
    }

    slam::Pose camera(const Eigen::Vector2d& at, double heading, double pitch) const {
        const Eigen::Vector3d forward(std::cos(heading) * std::cos(pitch),
                                      std::sin(heading) * std::cos(pitch), -std::sin(pitch));
        const Eigen::Vector3d right(std::sin(heading), -std::cos(heading), 0);
        Eigen::Matrix3d axes;
        axes << right, forward.cross(right), forward;
        slam::Pose pose = slam::Pose::Identity();
        pose.linear() = worldFromMap.transpose() * axes;
        pose.translation() = toMap({at.x(), at.y(), 0.3});
        return pose;
    }

    slam::Mark mark(const std::string& name, double x, double y) const {
        return {name, toMap({x, y, 0.3})};
    }
};

slam::FloorPlan smallPlan() {
    return {3, 2, 0.5, {0, 255, 10, 13, 32, 200}};  // includes whitespace bytes
}

}  // namespace

TEST(FloorPlan, WorldOriginIsBottomLeft) {
    const auto plan = smallPlan();
    EXPECT_TRUE(plan.worldFromPixel({0, 1}).isApprox(Eigen::Vector2d(0.25, 0.25)));
    EXPECT_TRUE(plan.worldFromPixel({2, 0}).isApprox(Eigen::Vector2d(1.25, 0.75)));
    EXPECT_TRUE(plan.pixelFromWorld({1.25, 0.75}).isApprox(Eigen::Vector2d(2, 0)));
}

TEST(Align, TwoMarksRecoverPoseAndScaleWithATiltedCamera) {
    const Drive drive(0.2);
    const auto alignment =
        slam::alignToPlan(drive.map, {drive.mark("a", 8, 4), drive.mark("b", 5, 6)},
                          {{"a", {8, 4}}, {"b", {5, 6}}}, false);
    EXPECT_NEAR(alignment.scale, drive.scale, 1e-9);
    const auto pose = alignment.toWorld(drive.camera({6, 2}, -2.0, 0.2));
    EXPECT_NEAR(pose.x, 6, 1e-9);
    EXPECT_NEAR(pose.y, 2, 1e-9);
    EXPECT_NEAR(pose.heading, -2.0, 1e-9);
}

TEST(Align, MisplacedThirdMarkShowsAsError) {
    const Drive drive(0);
    const std::vector<slam::Mark> marks{drive.mark("a", 8, 4), drive.mark("b", 5, 6),
                                        drive.mark("c", 2, 4)};
    const auto worst = [&](const std::vector<slam::PlanPoint>& points) {
        const auto errors = slam::alignmentErrors(
            slam::alignToPlan(drive.map, marks, points, false), marks);
        return *std::max_element(errors.begin(), errors.end());
    };
    EXPECT_LT(worst({{"a", {8, 4}}, {"b", {5, 6}}, {"c", {2, 4}}}), 1e-9);
    EXPECT_GT(worst({{"a", {8, 4}}, {"b", {5, 6}}, {"c", {2, 7}}}), 0.5);
}

TEST(Align, MetricMapKeepsItsScale) {
    const Drive drive(0);
    const auto alignment =
        slam::alignToPlan(drive.map, {drive.mark("a", 8, 4), drive.mark("b", 5, 6)},
                          {{"a", {8, 4}}, {"b", {5, 6}}}, true);
    EXPECT_EQ(alignment.scale, 1.0);
}

TEST(Align, RejectsUnusableMarks) {
    const Drive drive(0);
    const std::vector<slam::Mark> marks{drive.mark("a", 8, 4), drive.mark("b", 8, 4.001)};
    const auto align = [&](const std::vector<slam::PlanPoint>& points) {
        return slam::alignToPlan(drive.map, marks, points, false);
    };
    EXPECT_THROW(align({{"a", {8, 4}}}), slam::Error);
    EXPECT_THROW(align({{"a", {8, 4}}, {"unknown", {5, 6}}}), slam::Error);
    EXPECT_THROW(align({{"a", {8, 4}}, {"b", {5, 6}}}), slam::Error);
}

TEST(AlignedPlan, RoundTripAndReplace) {
    const auto dir = fs::temp_directory_path() / "slam_test_aligned_plan";
    fs::remove_all(dir);
    slam::AlignedPlan aligned{smallPlan(), {}};
    EXPECT_THROW(aligned.save(dir), slam::Error);  // not a map
    fs::create_directories(dir);
    std::ofstream(dir / "manifest.json") << "{}";
    EXPECT_FALSE(slam::AlignedPlan::load(dir));

    aligned.save(dir);
    fs::create_directory(dir / "expected_permissions");
    EXPECT_EQ(fs::status(dir / "floorplan").permissions(),
              fs::status(dir / "expected_permissions").permissions());
    fs::remove(dir / "expected_permissions");
    aligned.alignment.scale = 2;
    aligned.alignment.rotation =
        Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitX()).toRotationMatrix();
    aligned.alignment.translation = Eigen::Vector3d(1, 2, 3);
    aligned.alignment.points = {{"door", {0.5, 1}}};
    aligned.save(dir);

    const auto loaded = slam::AlignedPlan::load(dir);
    ASSERT_TRUE(loaded);
    EXPECT_EQ(loaded->plan.pixels, aligned.plan.pixels);
    const Eigen::Vector3d p(0.1, 0.2, 0.3);
    EXPECT_TRUE(loaded->alignment.toWorld(p).isApprox(aligned.alignment.toWorld(p), 1e-12));
    EXPECT_EQ(loaded->alignment.points.at(0).name, "door");

    fs::resize_file(dir / "floorplan/plan.pgm", 12);
    EXPECT_THROW(slam::AlignedPlan::load(dir), slam::Error);
}

TEST(Align, IgnoresTheSlopeOfAnAlmostStraightRoute) {
    slam::MapSnapshot map;
    for (int i = 0; i < 50; ++i) {
        slam::Pose pose = slam::Pose::Identity();  // level: y points down
        const double wobble = 0.001 * std::sin(i);
        pose.translation() = Eigen::Vector3d(wobble, 0.5 * wobble, 0.1 * i);
        map.keyframes.push_back({static_cast<std::uint64_t>(i), i, pose});
    }
    const auto alignment = slam::alignToPlan(map, {{"a", {0, 0, 0}}, {"b", {0, 0, 4}}},
                                             {{"a", {1, 1}}, {"b", {1, 5}}}, false);
    EXPECT_TRUE(alignment.rotation.row(2).transpose().isApprox(Eigen::Vector3d(0, -1, 0), 1e-9));
}

TEST(AlignedPlan, InvalidAlignmentKeepsTheOldPlan) {
    const auto dir = fs::temp_directory_path() / "slam_test_invalid_alignment";
    fs::remove_all(dir);
    fs::create_directories(dir);
    std::ofstream(dir / "manifest.json") << "{}";
    slam::AlignedPlan aligned{smallPlan(), {}};
    aligned.alignment.scale = 3;
    aligned.save(dir);
    aligned.alignment.scale = 0;
    EXPECT_THROW(aligned.save(dir), slam::Error);
    EXPECT_EQ(slam::AlignedPlan::load(dir)->alignment.scale, 3);

    std::ifstream in(dir / "floorplan/floorplan.json");
    std::string text((std::istreambuf_iterator<char>(in)), {});
    const auto at = text.find("1.0", text.find("orientation_xyzw"));
    ASSERT_NE(at, std::string::npos);
    std::ofstream(dir / "floorplan/floorplan.json") << text.replace(at, 3, "0.0");
    EXPECT_THROW(slam::AlignedPlan::load(dir), slam::Error);
}

TEST(AlignedPlan, ConcurrentSavesAndLoadsKeepGenerationsTogether) {
    const auto dir = fs::temp_directory_path() / "slam_test_concurrent_plans";
    fs::remove_all(dir);
    fs::create_directories(dir);
    std::ofstream(dir / "manifest.json") << "{}";
    slam::AlignedPlan initial{smallPlan(), {}};
    initial.plan.resolution = 1;
    initial.plan.pixels.assign(6, 1);
    initial.save(dir);

    std::vector<pid_t> children;
    for (int value : {2, 3}) {
        const auto child = fork();
        ASSERT_GE(child, 0);
        if (child == 0) {
            try {
                slam::AlignedPlan aligned{smallPlan(), {}};
                aligned.plan.resolution = value;
                aligned.plan.pixels.assign(6, static_cast<std::uint8_t>(value));
                for (int i = 0; i < 100; ++i) aligned.save(dir);
                _exit(0);
            } catch (...) {
                _exit(1);
            }
        }
        children.push_back(child);
    }
    for (int i = 0; i < 200; ++i) {
        const auto loaded = slam::AlignedPlan::load(dir);
        ASSERT_TRUE(loaded);
        for (const auto pixel : loaded->plan.pixels) {
            EXPECT_EQ(pixel, loaded->plan.resolution);
        }
    }
    for (const auto child : children) {
        int status = 0;
        ASSERT_EQ(waitpid(child, &status, 0), child);
        EXPECT_TRUE(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    }
    for (const auto& entry : fs::directory_iterator(dir)) {
        EXPECT_NE(entry.path().filename().string().find(".floorplan-"), 0u);
    }
    fs::remove_all(dir);
}
