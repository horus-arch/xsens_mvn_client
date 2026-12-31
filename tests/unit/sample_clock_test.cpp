/**
 * @file sample_clock_test.cpp
 * @brief Tests the time of the samples.
 */

#include "timing/sample_clock.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>

namespace xsens_mvn_client::test
{
namespace
{

using std::chrono::milliseconds;

constexpr milliseconds kPeriod{10};          /**< between two samples */
constexpr Clock::time_point kStart{kPeriod}; /**< the first arrival */

TEST(SampleClockTest, TheArrivalIsTheTimeWhenItIsWanted)
{
  SampleClock clock(TimeSource::ARRIVAL);
  EXPECT_EQ(clock.stamp(kPeriod, kStart, 2 * kPeriod), kStart);
  const Clock::time_point second = clock.stamp(kPeriod, kStart, kPeriod);
  EXPECT_GT(second, kStart) << "two samples never have the same time";
  EXPECT_LT(second, kStart + milliseconds(1));
  EXPECT_EQ(clock.stamp(kPeriod, kStart + milliseconds(90)), kStart + milliseconds(90));
}

TEST(SampleClockTest, AGroupIsSpreadBackwardsFromItsArrival)
{
  SampleClock clock(TimeSource::ESTIMATE);
  EXPECT_EQ(clock.stamp(kPeriod, kStart, 2 * kPeriod), kStart - 2 * kPeriod);
  EXPECT_EQ(clock.stamp(kPeriod, kStart, kPeriod), kStart - kPeriod);
  EXPECT_EQ(clock.stamp(kPeriod, kStart), kStart);
}

TEST(SampleClockTest, ALateArrivalDoesNotMoveTheTime)
{
  SampleClock clock(TimeSource::ESTIMATE);
  Clock::time_point last = clock.stamp(kPeriod, kStart);
  for (int i = 1; i < 500; ++i) {
    const Clock::time_point measured = kStart + i * kPeriod;
    const milliseconds late{i % 7 == 0 ? 80 : 0};
    const Clock::time_point time = clock.stamp(kPeriod, measured + late);
    ASSERT_GT(time, last);
    ASSERT_GE(time, measured - milliseconds(1)) << "never before it was measured";
    ASSERT_LE(time, measured + milliseconds(5)) << "sample " << i;
    last = time;
  }
}

TEST(SampleClockTest, ItComesBackAfterALateStart)
{
  SampleClock clock(TimeSource::ESTIMATE);
  static_cast<void>(clock.stamp(kPeriod, kStart + milliseconds(200))); /* 200 ms late */
  Clock::time_point time;
  for (int i = 1; i <= 20; ++i) {
    time = clock.stamp(kPeriod, std::max(kStart + i * kPeriod, kStart + milliseconds(200)));
  }
  for (int i = 21; i <= 1000; ++i) {
    time = clock.stamp(kPeriod, kStart + i * kPeriod);
  }
  EXPECT_LE(time - (kStart + 1000 * kPeriod), milliseconds(1));
}

TEST(SampleClockTest, WhatWasNotCountedIsNoticed)
{
  SampleClock clock(TimeSource::ESTIMATE);
  static_cast<void>(clock.stamp(kPeriod, kStart));
  const Clock::time_point after = kStart + milliseconds(500);
  EXPECT_EQ(clock.stamp(kPeriod, after), after);
}

}  // namespace
}  // namespace xsens_mvn_client::test
