#pragma once

#include "args.hpp"

#include <opencv2/core.hpp>

#include <filesystem>
#include <iosfwd>
#include <string>
#include <vector>

namespace slam::cli {

/// Set by Ctrl-C; long running commands finish their output and return.
bool interrupted();

/// Image window, silently disabled without a display or with --no-preview.
class Preview {
public:
    explicit Preview(const Args& args);
    ~Preview();
    /// Shows the image with text on top and returns the pressed key, or -1.
    int show(const cv::Mat& image, const std::string& text);

private:
    bool enabled_;
};

/// Lines typed on the terminal, read without blocking.
class CommandInput {
public:
    std::vector<std::string> poll();

private:
    std::string buffer_;
    bool closed_ = false;
};

int calibrate(const Args& args);
int record(const Args& args);
int map(const Args& args);
int localize(const Args& args, std::ostream& out);
int info(const Args& args, std::ostream& out);
int align(const Args& args);
int exportMap(const Args& args);
int importMap(const Args& args);

/// After extending a map: aligns the new map with the floor plan of the old one.
void carryAlignment(const std::filesystem::path& from, const std::filesystem::path& to);

}  // namespace slam::cli
