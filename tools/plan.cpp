#include "commands.hpp"

#include "../src/map/map_lock.hpp"
#include "slam/map/floorplan.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <iostream>
#include <sstream>

namespace slam::cli {
namespace {

namespace fs = std::filesystem;

std::vector<double> numberList(const std::string& text, std::size_t count, const char* usage) {
    std::vector<double> numbers;
    std::istringstream in(text);
    for (std::string part; std::getline(in, part, ',');) {
        try {
            std::size_t end = 0;
            numbers.push_back(std::stod(part, &end));
            if (end != part.size() || !std::isfinite(numbers.back())) throw Error("");
        } catch (const std::exception&) {
            throw Error(usage);
        }
    }
    if (numbers.size() != count) throw Error(usage);
    return numbers;
}

double planResolution(const Args& args) {
    if (args.has("resolution") == args.has("measure")) {
        throw Error("give either --resolution METRES_PER_PIXEL or --measure X1,Y1,X2,Y2,METRES");
    }
    if (args.has("resolution")) return args.number("resolution", 0);
    const auto m = numberList(args.get("measure"), 5, "--measure expects X1,Y1,X2,Y2,METRES");
    const double pixels = std::hypot(m[2] - m[0], m[3] - m[1]);
    if (!(pixels > 0)) throw Error("--measure needs two different pixels");
    return m[4] / pixels;
}

FloorPlan readPlan(const std::string& file, double resolution) {
    cv::Mat image = cv::imread(file, cv::IMREAD_UNCHANGED);
    if (image.empty()) throw Error("cannot read image " + file);
    if (image.depth() != CV_8U) throw Error("the floor plan must have 8 bits per channel");
    cv::Mat gray;
    if (image.channels() == 4) {
        // Drawings often have a transparent background, which means paper.
        gray.create(image.size(), CV_8UC1);
        for (int y = 0; y < image.rows; ++y) {
            for (int x = 0; x < image.cols; ++x) {
                const auto& p = image.at<cv::Vec4b>(y, x);
                const double luma = 0.114 * p[0] + 0.587 * p[1] + 0.299 * p[2];
                gray.at<std::uint8_t>(y, x) =
                    cv::saturate_cast<std::uint8_t>(255 + (luma - 255) * p[3] / 255);
            }
        }
    } else {
        gray = cv::imread(file, cv::IMREAD_GRAYSCALE);  // turns photos upright, as image editors do
        if (gray.empty()) throw Error("cannot read image " + file);
    }
    FloorPlan plan{gray.cols, gray.rows, resolution, {}};
    for (int y = 0; y < gray.rows; ++y) {
        plan.pixels.insert(plan.pixels.end(), gray.ptr(y), gray.ptr(y) + gray.cols);
    }
    plan.validate();
    return plan;
}

void drawOverlay(const AlignedPlan& aligned, const MapBundle& bundle, const std::string& file) {
    const auto& plan = aligned.plan;
    const cv::Mat gray(plan.height, plan.width, CV_8UC1,
                       const_cast<std::uint8_t*>(plan.pixels.data()));
    cv::Mat image;
    cv::cvtColor(gray, image, cv::COLOR_GRAY2BGR);
    const auto pixel = [&](const Eigen::Vector2d& world) {
        const Eigen::Vector2d p = plan.pixelFromWorld(world);
        return cv::Point(cvRound(p.x()), cvRound(p.y()));
    };
    const auto onPlan = [&](const Eigen::Vector3d& mapPoint) {
        return pixel(aligned.alignment.toWorld(mapPoint).head<2>());
    };
    const int size = std::max(1, std::max(plan.width, plan.height) / 400);
    for (std::size_t i = 1; i < bundle.map.keyframes.size(); ++i) {
        cv::line(image, onPlan(bundle.map.keyframes[i - 1].pose.translation()),
                 onPlan(bundle.map.keyframes[i].pose.translation()), {255, 80, 0}, size, cv::LINE_AA);
    }
    for (const auto& point : aligned.alignment.points) {
        cv::circle(image, pixel(point.position), 4 * size, {0, 160, 0}, size, cv::LINE_AA);
    }
    for (const auto& mark : bundle.marks) {
        const auto at = onPlan(mark.position);
        cv::circle(image, at, 2 * size, {0, 0, 255}, cv::FILLED, cv::LINE_AA);
        cv::putText(image, mark.name, at + cv::Point(5 * size, 0), cv::FONT_HERSHEY_SIMPLEX,
                    0.4 * size, {0, 0, 255}, size, cv::LINE_AA);
    }
    if (!cv::imwrite(file, image)) throw Error("cannot write " + file);
}

void printErrors(const Alignment& alignment, const std::vector<Mark>& marks) {
    const auto errors = alignmentErrors(alignment, marks);
    double worst = 0;
    for (std::size_t i = 0; i < errors.size(); ++i) {
        std::cerr << "  " << alignment.points[i].name << ": " << errors[i] << " m off" << std::endl;
        worst = std::max(worst, errors[i]);
    }
    if (worst > 0.2) {
        std::cerr << "warning: large errors; check the positions, the plan's resolution and that "
                     "the plan is not mirrored. If they are right, the map is distorted: map again"
                  << std::endl;
    }
}

/// Runs a program and returns what it printed.
std::string run(std::vector<std::string> command) {
    std::vector<char*> argv;
    for (auto& word : command) argv.push_back(word.data());
    argv.push_back(nullptr);
    int ends[2];
    if (pipe(ends) != 0) throw Error("cannot start " + command[0]);
    const pid_t child = fork();
    if (child == 0) {
        dup2(ends[1], STDOUT_FILENO);
        close(ends[0]);
        close(ends[1]);
        execvp(argv[0], argv.data());
        _exit(127);
    }
    close(ends[1]);
    std::string output;
    if (child > 0) {
        char data[4096];
        for (;;) {
            const auto count = read(ends[0], data, sizeof(data));
            if (count > 0) output.append(data, static_cast<std::size_t>(count));
            else if (count == 0 || errno != EINTR) break;
        }
    }
    close(ends[0]);
    if (child < 0) throw Error("cannot start " + command[0]);
    int status = 0;
    while (waitpid(child, &status, 0) < 0) {
        if (errno != EINTR) throw Error("lost track of " + command[0]);
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) throw Error(command[0] + " failed");
    return output;
}

/// The path without a trailing slash, which must not exist yet.
fs::path newPath(const std::string& text) {
    fs::path path = fs::absolute(text).lexically_normal();
    if (!path.has_filename()) path = path.parent_path();
    if (fs::exists(fs::symlink_status(path))) throw Error(path.string() + " exists already");
    return path;
}

/// A new private directory next to the final path, removed at the end.
class Staging {
public:
    explicit Staging(const fs::path& target) {
        fs::create_directories(target.parent_path());
        auto pattern = (target.parent_path() / ".slam-XXXXXX").string();
        if (!mkdtemp(pattern.data())) throw Error("cannot write to " + target.parent_path().string());
        path_ = pattern;
    }
    ~Staging() {
        std::error_code ec;
        fs::remove_all(path_, ec);
    }
    Staging(const Staging&) = delete;
    Staging& operator=(const Staging&) = delete;
    const fs::path& path() const { return path_; }

private:
    fs::path path_;
};

/// Moves a finished result into place, never replacing anything.
void publish(const fs::path& from, const fs::path& to) {
    if (renameat2(AT_FDCWD, from.c_str(), AT_FDCWD, to.c_str(), RENAME_NOREPLACE) == 0) return;
    if (errno == EEXIST) throw Error(to.string() + " exists already");
    throw Error("cannot publish " + to.string() + ": " + std::strerror(errno));
}

}  // namespace

int align(const Args& args) {
    const fs::path dir = args.require("map");
    const auto bundle = MapBundle::load(dir);
    AlignedPlan aligned;
    aligned.plan = readPlan(args.require("plan"), planResolution(args));

    std::vector<PlanPoint> points;
    for (const auto& entry : args.all("point")) {
        const char* usage = "--point expects NAME=X,Y in pixels of the floor plan";
        const auto equals = entry.second.rfind('=');
        if (equals == std::string::npos || equals == 0) throw Error(usage);
        const auto name = entry.second.substr(0, equals);
        const auto xy = numberList(entry.second.substr(equals + 1), 2, usage);
        for (const auto& point : points) {
            if (point.name == name) throw Error("--point " + name + " is given twice");
        }
        if (xy[0] < 0 || xy[1] < 0 || xy[0] >= aligned.plan.width || xy[1] >= aligned.plan.height) {
            throw Error("--point " + name + " is outside the floor plan");
        }
        points.push_back({name, aligned.plan.worldFromPixel({xy[0], xy[1]})});
    }
    const auto overlay = args.get("overlay");
    args.rejectUnknown();

    aligned.alignment = alignToPlan(bundle.map, bundle.marks, points, bundle.metricScale);
    if (!overlay.empty()) drawOverlay(aligned, bundle, overlay);
    aligned.save(dir);
    std::cerr << "aligned: 1 map unit is " << aligned.alignment.scale << " m" << std::endl;
    if (points.size() == 2 && !bundle.metricScale) {
        std::cerr << "two marks always fit exactly; add a third to reveal mistakes" << std::endl;
    } else {
        printErrors(aligned.alignment, bundle.marks);
    }
    return 0;
}

void carryAlignment(const fs::path& from, const fs::path& to) {
    try {
        auto aligned = AlignedPlan::load(from);
        if (!aligned) return;
        const auto bundle = MapBundle::load(to);
        aligned->alignment = alignToPlan(bundle.map, bundle.marks, aligned->alignment.points,
                                         bundle.metricScale);
        aligned->save(to);
        std::cerr << "floor plan carried over" << std::endl;
        printErrors(aligned->alignment, bundle.marks);
    } catch (const std::exception& e) {
        std::cerr << "warning: the floor plan was not carried over, run `slam align` again: "
                  << e.what() << std::endl;
    }
}

int exportMap(const Args& args) {
    const fs::path dir = args.require("map");
    const fs::path out = newPath(args.require("out"));
    args.rejectUnknown();
    MapBundle::load(dir);

    const auto source = fs::canonical(dir);
    const auto parent = fs::weakly_canonical(out.parent_path());
    if (std::mismatch(source.begin(), source.end(), parent.begin(), parent.end()).first ==
        source.end()) {
        throw Error("export destination must be outside the map");
    }
    const Staging staging(out);
    const auto archive = staging.path() / "map.tar.gz";
    const detail::MapLock lock(dir, LOCK_SH);
    run({"tar", "--create", "--gzip", "--file", archive.string(), "--owner=0", "--group=0",
         "--numeric-owner", "--directory", fs::absolute(dir).string(), "."});
    publish(archive, out);
    std::cerr << "exported to " << out.string() << std::endl;
    return 0;
}

int importMap(const Args& args) {
    const fs::path in = args.require("in");
    const fs::path out = newPath(args.require("out"));
    args.rejectUnknown();
    if (!fs::is_regular_file(in)) throw Error("cannot read " + in.string());
    const Staging staging(out);
    const auto archive = (staging.path() / "input.tar.gz").string();
    fs::copy_file(in, archive);

    std::istringstream members(run({"tar", "--list", "--verbose", "--gzip", "--file", archive}));
    for (std::string member; std::getline(members, member);) {
        if (member.empty() || (member[0] != '-' && member[0] != 'd')) {
            throw Error("the archive contains links or special files; refusing it");
        }
    }
    const auto map = staging.path() / "map";
    fs::create_directory(map);
    run({"tar", "--extract", "--gzip", "--file", archive, "--no-same-owner",
         "--no-same-permissions", "--directory", map.string()});
    const auto bundle = MapBundle::load(map);
    AlignedPlan::load(map);
    bool hasEngineData = false;
    if (fs::is_directory(MapBundle::engineDir(map))) {
        for (const auto& file : fs::recursive_directory_iterator(MapBundle::engineDir(map))) {
            hasEngineData = hasEngineData || (file.is_regular_file() && file.file_size() > 0);
        }
    }
    if (bundle.engine == "orbslam3") {
        const auto atlas = MapBundle::engineDir(map) / "atlas.osa";
        hasEngineData = fs::is_regular_file(atlas) && fs::file_size(atlas) > 0;
    }
    if (!hasEngineData) throw Error("the archive has no engine data");
    publish(map, out);
    std::cerr << "imported a map of the " << bundle.engine << " engine with "
              << bundle.map.keyframes.size() << " keyframes to " << out.string() << std::endl;
    return 0;
}

}  // namespace slam::cli
