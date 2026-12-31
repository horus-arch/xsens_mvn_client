/**
 * @file mvn_clock_test.cpp
 * @brief Tests the time of the moments of MVN.
 */

#include "timing/mvn_clock.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>

namespace xsens_mvn_client
{
namespace
{

using std::chrono::milliseconds;

/** @brief A clock, and all times as milliseconds from its start. */
class MvnClockTest : public testing::Test
{
protected:
  /**
   * @brief Gives one datagram to the clock.
   * @param counter Its counter.
   * @param time_code What the clock of MVN shows [ms].
   * @param arrival When it arrives [ms].
   * @return Its time [ms].
   */
  double timeOf(std::uint32_t counter, std::uint32_t time_code, int arrival)
  {
    const Clock::time_point time = clock_.stamp(counter, time_code, start_ + milliseconds(arrival));
    return std::chrono::duration<double, std::milli>(time - start_).count();
  }

  MvnClock clock_{TimeSource::ESTIMATE};           /**< what is tested */
  Clock::time_point start_{std::chrono::hours(1)}; /**< when the first datagram arrives */
};

TEST_F(MvnClockTest, ADelayOfTheNetworkIsNotInTheTime)
{
  double last = -1.0;
  for (int i = 0; i < 600; ++i) {
    const double measured = i * 1000.0 / 60.0;
    const int delay = i % 7 == 3 ? 0 : 1 + i % 40; /* 0 now and then */
    const auto shown = static_cast<int>(measured);
    const double time = timeOf(
      static_cast<std::uint32_t>(i), 5000 + static_cast<std::uint32_t>(shown), shown + delay);
    if (i > 10) {
      EXPECT_NEAR(time, measured, 8.0) << i;
    }
    EXPECT_GT(time, last);
    EXPECT_LE(time, shown + delay);
    last = time;
  }
}

TEST_F(MvnClockTest, AllDatagramsOfAMomentHaveTheSameTime)
{
  for (const TimeSource source : {TimeSource::ESTIMATE, TimeSource::ARRIVAL}) {
    clock_ = MvnClock(source);
    timeOf(1, 1000, 0);
    const double first = timeOf(2, 1017, 20);
    timeOf(3, 1033, 33); /* the network changed the order */
    EXPECT_EQ(timeOf(2, 1017, 34), first);
  }
}

TEST_F(MvnClockTest, ADatagramThatIsLateDoesNotMoveTheClock)
{
  timeOf(1, 1000, 0);
  timeOf(3, 1034, 34);
  EXPECT_EQ(timeOf(2, 1017, 40), 17.0);
  EXPECT_EQ(timeOf(2, 1017, 41), 17.0) << "and the next one of the same moment";
  EXPECT_NEAR(timeOf(4, 1051, 60), 51.0, 1.1);
}

TEST_F(MvnClockTest, ARecordingThatBeginsAgainGoesOnWithTheArrival)
{
  EXPECT_EQ(timeOf(900, 90'000, 0), 0.0);
  EXPECT_EQ(timeOf(901, 90'017, 17), 17.0);
  EXPECT_EQ(timeOf(0, 0, 34), 34.0) << "the playback starts its next round";
  EXPECT_NEAR(timeOf(1, 17, 55), 51.0, 1.1);
}

TEST_F(MvnClockTest, AfterAPauseTheTimeIsNotBehind)
{
  timeOf(1, 1000, 0);
  EXPECT_EQ(timeOf(2, 1017, 20'000), 20'000.0) << "MVN was paused: its clock goes on where it was";
}

TEST_F(MvnClockTest, AJumpForwardIsNotInTheFuture)
{
  timeOf(1, 1000, 0);
  EXPECT_EQ(timeOf(2, 60'000, 17), 17.0);
  EXPECT_EQ(timeOf(3, 60'017, 34), 34.0);
}

TEST_F(MvnClockTest, AClockThatStandsStillGivesTheArrival)
{
  for (std::uint32_t i = 0; i < 5; ++i) {
    EXPECT_EQ(timeOf(i, 0, static_cast<int>(i) * 17), i * 17.0);
  }
}

TEST_F(MvnClockTest, OrItIsTheTimeOfTheArrival)
{
  clock_ = MvnClock(TimeSource::ARRIVAL);
  EXPECT_EQ(timeOf(1, 1000, 0), 0.0);
  EXPECT_EQ(timeOf(2, 1017, 45), 45.0);
  EXPECT_EQ(timeOf(3, 1033, 46), 46.0);
}

}  // namespace
}  // namespace xsens_mvn_client
