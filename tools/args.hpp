#pragma once

#include "slam/core/types.hpp"

#include <cmath>
#include <map>
#include <set>
#include <string>

namespace slam::cli {

/// `--name value` and `--flag` options. Every option given must be read by the command.
class Args {
public:
    Args(int argc, char** argv, int first) {
        static const std::set<std::string> flags{"fast", "no-preview", "fisheye", "help", "view"};
        for (int i = first; i < argc; ++i) {
            const std::string arg = argv[i];
            if (arg.rfind("--", 0) != 0) throw Error("unexpected argument '" + arg + "'");
            const auto name = arg.substr(2);
            if (flags.count(name)) {
                values_.emplace(name, "");
            } else {
                if (i + 1 >= argc) throw Error("--" + name + " needs a value");
                values_.emplace(name, argv[++i]);
            }
        }
    }

    bool has(const std::string& name) const {
        used_.insert(name);
        return values_.count(name) > 0;
    }

    std::string get(const std::string& name, const std::string& fallback = "") const {
        used_.insert(name);
        const auto found = values_.find(name);
        return found == values_.end() ? fallback : found->second;
    }

    std::string require(const std::string& name) const {
        if (!has(name)) throw Error("--" + name + " is required");
        return get(name);
    }

    double number(const std::string& name, double fallback) const {
        if (!has(name)) return fallback;
        try {
            std::size_t end = 0;
            const auto text = get(name);
            const double value = std::stod(text, &end);
            if (end == text.size() && std::isfinite(value)) return value;
        } catch (const std::exception&) {
        }
        throw Error("--" + name + " must be a number");
    }

    int integer(const std::string& name, int fallback, int least, int most) const {
        const double value = number(name, fallback);
        if (value < least || value > most || value != std::floor(value)) {
            throw Error("--" + name + " must be a whole number from " + std::to_string(least) +
                        " to " + std::to_string(most));
        }
        return static_cast<int>(value);
    }

    std::multimap<std::string, std::string> all(const std::string& name) const {
        used_.insert(name);
        const auto range = values_.equal_range(name);
        return {range.first, range.second};
    }

    /// Call after reading all options, to catch typing errors.
    void rejectUnknown() const {
        for (const auto& entry : values_) {
            if (!used_.count(entry.first)) throw Error("unknown option --" + entry.first);
        }
    }

private:
    std::multimap<std::string, std::string> values_;
    mutable std::set<std::string> used_;
};

}  // namespace slam::cli
