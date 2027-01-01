#include "video_timestamp.hpp"

#include <gtest/gtest.h>

#include <limits>

TEST(VideoTimestamp, UsesDecodedTimestamps) {
    slam::cli::detail::VideoTimestampGenerator timestamps(25);
    EXPECT_EQ(timestamps.next(0), 0);
    EXPECT_EQ(timestamps.next(47.5), 47'500'000);
    EXPECT_EQ(timestamps.next(93), 93'000'000);
}

TEST(VideoTimestamp, FallsBackForUnavailableOrInvalidTimestamps) {
    slam::cli::detail::VideoTimestampGenerator timestamps(25);
    EXPECT_EQ(timestamps.next(std::numeric_limits<double>::quiet_NaN()), 0);
    EXPECT_EQ(timestamps.next(-1), 40'000'000);
    EXPECT_EQ(timestamps.next(std::numeric_limits<double>::infinity()), 80'000'000);
    EXPECT_EQ(timestamps.next(0), 120'000'000);
}

TEST(VideoTimestamp, KeepsFallbackMonotonicAfterLargeDecodedTimestamp) {
    slam::cli::detail::VideoTimestampGenerator timestamps(25);
    EXPECT_EQ(timestamps.next(1'000), 1'000'000'000);
    EXPECT_EQ(timestamps.next(std::numeric_limits<double>::quiet_NaN()), 1'040'000'000);
    EXPECT_EQ(timestamps.next(1'080), 1'080'000'000);
}

TEST(VideoTimestamp, UsesSafeNominalRateWhenFpsIsInvalid) {
    slam::cli::detail::VideoTimestampGenerator timestamps(
        std::numeric_limits<double>::infinity());
    EXPECT_EQ(timestamps.next(-1), 0);
    EXPECT_EQ(timestamps.next(-1), 33'333'333);
}
