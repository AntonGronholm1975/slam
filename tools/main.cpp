#include "commands.hpp"

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <poll.h>
#include <unistd.h>

#include <csignal>
#include <cstdlib>
#include <iostream>

namespace slam::cli {
namespace {

volatile std::sig_atomic_t gInterrupted = 0;

void onSignal(int signal) {
    gInterrupted = 1;
    std::signal(signal, SIG_DFL);  // a second Ctrl-C ends the program
}

const char* kUsage =
    "usage: slam <command> [options]\n"
    "\n"
    "  calibrate --out camera.json <source> [--board 9x6] [--square 0.025] [--fisheye]\n"
    "  record    --out DIR <source> [--duration SECONDS]\n"
    "  map       --calib camera.json --out MAP <source> [--load OLDMAP] [--mode mono|rgbd]\n"
    "  localize  --map MAP <source>\n"
    "  info      --map MAP\n"
    "  show      --map MAP\n"
    "  align     --map MAP --plan IMAGE --point NAME=X,Y --point NAME=X,Y ... [--overlay IMAGE]\n"
    "            (--resolution METRES_PER_PIXEL | --measure X1,Y1,X2,Y2,METRES)\n"
    "  export    --map MAP --out FILE.tar.gz\n"
    "  import    --in FILE.tar.gz --out MAP\n"
    "  plan      --map MAP --from PLACE --to PLACE [--robot-radius METRES] [--overlay IMAGE]\n"
    "  navigate  --map MAP --to PLACE <source> [--robot-radius METRES] [--max-speed M/S]\n"
    "            [--max-turn-rate RAD/S] [--camera-forward METRES] [--motor-delay SECONDS]\n"
    "\n"
    "PLACE: a mark, or X,Y in metres on the floor plan\n"
    "<source>: --camera N | --video FILE | --dataset DIR [--depth-factor F] [--fast]\n"
    "common:   --no-preview, --engine NAME, --option key=value\n"
    "viewer:   --view | --view-connect URL | --view-save FILE.rrd  (map, localize, navigate, show)\n";

}  // namespace

bool interrupted() { return gInterrupted != 0; }

Preview::Preview(const Args& args)
    : enabled_(!args.has("no-preview") &&
               (std::getenv("DISPLAY") || std::getenv("WAYLAND_DISPLAY"))) {}

Preview::~Preview() {
    if (enabled_) cv::destroyAllWindows();
}

int Preview::show(const cv::Mat& image, const std::string& text) {
    if (!enabled_) return -1;
    cv::Mat shown;
    if (image.channels() == 1) cv::cvtColor(image, shown, cv::COLOR_GRAY2BGR);
    else shown = image.clone();
    cv::putText(shown, text, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 0, 0}, 3);
    cv::putText(shown, text, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 255, 0}, 1);
    cv::imshow("slam", shown);
    return cv::waitKey(1);
}

std::vector<std::string> CommandInput::poll() {
    pollfd fd{STDIN_FILENO, POLLIN, 0};
    if (!closed_ && ::poll(&fd, 1, 0) > 0) {
        char data[256];
        const auto count = ::read(STDIN_FILENO, data, sizeof(data));
        if (count > 0) buffer_.append(data, static_cast<std::size_t>(count));
        else closed_ = true;
    }
    std::vector<std::string> lines;
    for (auto end = buffer_.find('\n'); end != std::string::npos; end = buffer_.find('\n')) {
        lines.push_back(buffer_.substr(0, end));
        buffer_.erase(0, end + 1);
    }
    return lines;
}

}  // namespace slam::cli

int main(int argc, char** argv) {
    using namespace slam::cli;
    // Engines print to stdout; keep it for the results of this tool.
    std::ostream out(std::cout.rdbuf());
    std::cout.rdbuf(std::cerr.rdbuf());

    const std::string command = argc > 1 ? argv[1] : "";
    if (command.empty() || command == "help" || command == "--help") {
        out << kUsage;
        return command.empty() ? 1 : 0;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    try {
        const Args args(argc, argv, 2);
        if (args.has("help")) {
            out << kUsage;
            return 0;
        }
        if (command == "calibrate") return calibrate(args);
        if (command == "record") return record(args);
        if (command == "map") return map(args);
        if (command == "localize") return localize(args, out);
        if (command == "info") return info(args, out);
        if (command == "show") return show(args);
        if (command == "align") return align(args);
        if (command == "export") return exportMap(args);
        if (command == "import") return importMap(args);
        if (command == "plan") return plan(args, out);
        if (command == "navigate") return navigate(args, out);
        std::cerr << "unknown command '" << command << "'\n" << kUsage;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << std::endl;
    }
    return 1;
}
