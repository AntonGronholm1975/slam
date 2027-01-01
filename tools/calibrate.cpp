#include "commands.hpp"
#include "source.hpp"

#include "slam/core/camera.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <iostream>

namespace slam::cli {
namespace {

cv::Size parseBoard(const std::string& text) {
    const auto x = text.find('x');
    try {
        if (x != std::string::npos) {
            const cv::Size size(std::stoi(text.substr(0, x)), std::stoi(text.substr(x + 1)));
            if (size.width > 2 && size.height > 2) return size;
        }
    } catch (const std::exception&) {
    }
    throw Error("--board expects inner corner counts such as 9x6");
}

/// Views that barely differ add nothing to a calibration.
bool isNewView(const std::vector<std::vector<cv::Point2f>>& views,
               const std::vector<cv::Point2f>& corners, int width) {
    for (const auto& view : views) {
        double moved = 0;
        for (std::size_t i = 0; i < corners.size(); ++i) moved += cv::norm(corners[i] - view[i]);
        if (moved / static_cast<double>(corners.size()) < 0.05 * width) return false;
    }
    return true;
}

}  // namespace

int calibrate(const Args& args) {
    const std::filesystem::path out = args.require("out");
    const cv::Size board = parseBoard(args.get("board", "9x6"));
    const double square = args.number("square", 0.025);
    const bool fisheye = args.has("fisheye");
    const auto wanted = static_cast<std::size_t>(args.number("views", 30));
    const double fps = args.number("fps", 30);
    auto source = openSource(args, static_cast<int>(args.number("width", 640)),
                             static_cast<int>(args.number("height", 480)), fps, false);
    Preview preview(args);
    args.rejectUnknown();

    std::cerr << "Show the chessboard from many angles and distances, covering the image edges."
              << std::endl;
    std::vector<std::vector<cv::Point2f>> views;
    cv::Size size;
    Captured captured;
    std::optional<Timestamp> last;
    while (views.size() < wanted && !interrupted() && source->next(captured)) {
        cv::Mat gray = captured.image;
        if (gray.channels() == 3) cv::cvtColor(captured.image, gray, cv::COLOR_BGR2GRAY);
        size = gray.size();
        std::vector<cv::Point2f> corners;
        const bool found = cv::findChessboardCorners(
            gray, board, corners,
            cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE |
                cv::CALIB_CB_FAST_CHECK);
        if (found && (!last || captured.time - *last >= 700'000'000) &&
            isNewView(views, corners, size.width)) {
            cv::cornerSubPix(gray, corners, {11, 11}, {-1, -1},
                             {cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 30, 0.01});
            views.push_back(corners);
            last = captured.time;
            std::cerr << "view " << views.size() << " of " << wanted << std::endl;
        }
        cv::Mat shown = captured.image.clone();
        if (found) cv::drawChessboardCorners(shown, board, corners, true);
        const int key = preview.show(shown, std::to_string(views.size()) + "/" +
                                                std::to_string(wanted) + "   q: calibrate now");
        if (key == 'q' || key == 27) break;
    }
    if (views.size() < 8) {
        throw Error("need at least 8 different chessboard views, got " +
                    std::to_string(views.size()));
    }

    std::vector<cv::Point3f> corners3d;
    for (int y = 0; y < board.height; ++y) {
        for (int x = 0; x < board.width; ++x) {
            corners3d.emplace_back(static_cast<float>(x * square), static_cast<float>(y * square),
                                   0.0f);
        }
    }
    const std::vector<std::vector<cv::Point3f>> objects(views.size(), corners3d);

    cv::Mat K = cv::Mat::eye(3, 3, CV_64F), distortion;
    std::vector<cv::Mat> rotations, translations;
    std::cerr << "Calibrating..." << std::endl;
    const double error =
        fisheye ? cv::fisheye::calibrate(objects, views, size, K, distortion, rotations,
                                         translations,
                                         cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC |
                                             cv::fisheye::CALIB_FIX_SKEW)
                : cv::calibrateCamera(objects, views, size, K, distortion, rotations, translations);

    CameraModel camera;
    camera.type = fisheye ? CameraModel::Type::Fisheye : CameraModel::Type::Pinhole;
    camera.width = size.width;
    camera.height = size.height;
    camera.fps = fps;
    camera.fx = K.at<double>(0, 0);
    camera.fy = K.at<double>(1, 1);
    camera.cx = K.at<double>(0, 2);
    camera.cy = K.at<double>(1, 2);
    const int terms = fisheye ? 4 : 5;
    for (int i = 0; i < terms; ++i) camera.distortion.push_back(distortion.at<double>(i));
    camera.validate();
    camera.save(out);
    std::cerr << "reprojection error " << error << " px, saved " << out.string() << std::endl;
    if (error > 1.0) {
        std::cerr << "warning: the error is high; repeat with a flat board and sharp images"
                  << std::endl;
    }
    return 0;
}

int record(const Args& args) {
    const std::filesystem::path out = args.require("out");
    const double duration = args.number("duration", 0);
    auto source = openSource(args, static_cast<int>(args.number("width", 640)),
                             static_cast<int>(args.number("height", 480)), args.number("fps", 30),
                             false);
    Preview preview(args);
    args.rejectUnknown();

    DatasetWriter writer(out);
    CommandInput input;
    std::cerr << "Recording. Type `stop` or press Ctrl-C to end." << std::endl;
    Captured captured;
    std::optional<Timestamp> first;
    bool stop = false;
    while (!stop && !interrupted() && source->next(captured)) {
        if (!first) first = captured.time;
        writer.write(captured);
        for (const auto& command : input.poll()) stop = stop || command == "stop" || command == "q";
        const int key = preview.show(captured.image, "recording   q: stop");
        if (key == 'q' || key == 27) stop = true;
        if (duration > 0 && toSeconds(captured.time - *first) >= duration) stop = true;
    }
    std::cerr << "recorded " << writer.size() << " frames to " << out.string() << std::endl;
    return writer.size() > 0 ? 0 : 1;
}

}  // namespace slam::cli
