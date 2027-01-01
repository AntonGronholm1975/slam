#include "commands.hpp"

#include "slam/map/floorplan.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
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
    } else if (image.channels() == 3) {
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
    } else if (image.channels() == 1) {
        gray = image;
    } else {
        throw Error("unsupported floor plan image");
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

void run(std::vector<std::string> command) {
    std::vector<char*> argv;
    for (auto& word : command) argv.push_back(word.data());
    argv.push_back(nullptr);
    const pid_t child = fork();
    if (child < 0) throw Error("cannot start " + command[0]);
    if (child == 0) {
        execvp(argv[0], argv.data());
        _exit(127);
    }
    int status = 0;
    while (waitpid(child, &status, 0) < 0) {
        if (errno != EINTR) throw Error("lost track of " + command[0]);
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) throw Error(command[0] + " failed");
}

/// Removes the path when a command fails half way.
class Staging {
public:
    explicit Staging(fs::path path) : path_(std::move(path)) { fs::remove_all(path_); }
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
    auto aligned = AlignedPlan::load(from);
    if (!aligned) return;
    const auto bundle = MapBundle::load(to);
    try {
        aligned->alignment = alignToPlan(bundle.map, bundle.marks, aligned->alignment.points,
                                         bundle.metricScale);
    } catch (const Error& e) {
        std::cerr << "warning: the floor plan was not carried over, run `slam align` again: "
                  << e.what() << std::endl;
        return;
    }
    aligned->save(to);
    std::cerr << "floor plan carried over" << std::endl;
    printErrors(aligned->alignment, bundle.marks);
}

int exportMap(const Args& args) {
    const fs::path dir = args.require("map");
    const fs::path out = args.require("out");
    args.rejectUnknown();
    MapBundle::load(dir);
    if (fs::exists(out)) throw Error(out.string() + " exists already");

    const Staging staging(out.string() + ".partial");
    run({"tar", "--create", "--gzip", "--file", fs::absolute(staging.path()).string(),
         "--owner=0", "--group=0", "--numeric-owner", "--directory", fs::absolute(dir).string(),
         "."});
    fs::rename(staging.path(), out);
    std::cerr << "exported to " << out.string() << std::endl;
    return 0;
}

int importMap(const Args& args) {
    const fs::path in = args.require("in");
    const fs::path out = args.require("out");
    args.rejectUnknown();
    if (!fs::is_regular_file(in)) throw Error("cannot read " + in.string());
    if (fs::exists(out)) throw Error(out.string() + " exists already");

    const Staging staging(out.string() + ".partial");
    fs::create_directories(staging.path());
    run({"tar", "--extract", "--gzip", "--file", fs::absolute(in).string(), "--no-same-owner",
         "--no-same-permissions", "--directory", fs::absolute(staging.path()).string()});
    for (const auto& entry : fs::recursive_directory_iterator(staging.path())) {
        const auto type = entry.symlink_status().type();
        if (type != fs::file_type::regular && type != fs::file_type::directory) {
            throw Error("the archive contains links or special files; refusing it");
        }
    }
    const auto bundle = MapBundle::load(staging.path());
    AlignedPlan::load(staging.path());
    if (!fs::is_directory(MapBundle::engineDir(staging.path()))) {
        throw Error("the archive has no engine data");
    }
    fs::rename(staging.path(), out);
    std::cerr << "imported a map of the " << bundle.engine << " engine with "
              << bundle.map.keyframes.size() << " keyframes to " << out.string() << std::endl;
    return 0;
}

}  // namespace slam::cli
