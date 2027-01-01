#pragma once

#include "slam/core/types.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <filesystem>

namespace slam::detail {

class MapLock {
public:
    MapLock(const std::filesystem::path& dir, int operation) {
        fd_ = open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (fd_ < 0) throw Error("cannot open map " + dir.string() + ": " + std::strerror(errno));
        int result;
        do {
            result = flock(fd_, operation);
        } while (result != 0 && errno == EINTR);
        if (result != 0) {
            const std::string message = std::strerror(errno);
            close(fd_);
            throw Error("cannot lock map " + dir.string() + ": " + message);
        }
    }
    ~MapLock() { close(fd_); }
    MapLock(const MapLock&) = delete;
    MapLock& operator=(const MapLock&) = delete;

private:
    int fd_;
};

}  // namespace slam::detail
