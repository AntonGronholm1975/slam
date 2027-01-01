#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace slam::cli::detail {

class VideoTimestampGenerator {
public:
    using Timestamp = std::int64_t;

    explicit VideoTimestampGenerator(double fps)
        : fps_(std::isfinite(fps) && fps > 0 ? fps : 30.0) {
        const long double duration = 1.0e9L / fps_;
        const Timestamp safeLimit = std::numeric_limits<Timestamp>::max() / 2;
        frameDuration_ = duration >= safeLimit
                             ? safeLimit
                             : std::max<Timestamp>(1, static_cast<Timestamp>(std::llround(duration)));
    }

    Timestamp next(double positionMs) {
        Timestamp decoded = 0;
        const long double nanoseconds = static_cast<long double>(positionMs) * 1.0e6L;
        const long double maxTimestamp = std::numeric_limits<Timestamp>::max() / 2;
        const bool valid = std::isfinite(positionMs) && positionMs >= 0 &&
                           nanoseconds < maxTimestamp - 0.5L;
        if (valid) decoded = static_cast<Timestamp>(std::llround(nanoseconds));

        Timestamp time;
        if (valid && (!hasLast_ || decoded > last_)) {
            time = decoded;
        } else {
            const long double nominal = frameIndex_ * 1.0e9L / fps_;
            const long double bounded = std::min(nominal, maxTimestamp - 1.0L);
            time = static_cast<Timestamp>(std::llround(bounded));
            if (hasLast_ && time <= last_) {
                time = last_ <= std::numeric_limits<Timestamp>::max() - frameDuration_
                           ? last_ + frameDuration_
                           : std::numeric_limits<Timestamp>::max();
            }
        }

        last_ = time;
        hasLast_ = true;
        ++frameIndex_;
        return time;
    }

private:
    double fps_;
    Timestamp frameDuration_;
    std::uint64_t frameIndex_ = 0;
    Timestamp last_ = 0;
    bool hasLast_ = false;
};

}  // namespace slam::cli::detail
