/**
 * @file stream_test.cpp
 * @brief Datagrams to whole moments, and the moments that are missing.
 */

#include "connection/stream.hpp"

#include <gtest/gtest.h>

#include <initializer_list>
#include <optional>

namespace xsens_mvn_client
{
namespace
{

/** @brief A datagram without items. */
Datagram make(DatagramType type, std::uint32_t counter, std::uint8_t part = 0, bool is_last = true)
{
  Datagram datagram;
  datagram.type = static_cast<int>(type);
  datagram.counter = counter;
  datagram.part = part;
  datagram.is_last = is_last;
  return datagram;
}

/** @brief Hands over these types of one moment, and gives the number of moments that are whole. */
std::size_t feed(
  Stream & stream, std::uint32_t counter, const std::initializer_list<DatagramType> & types)
{
  std::size_t count = 0;
  for (const DatagramType type : types) {
    count += stream.add(make(type, counter)) ? 1U : 0U;
  }
  return count;
}

constexpr auto kAngles = DatagramType::JOINT_ANGLES; /**< a kind with one type */

TEST(Stream, AKindWithOneTypeIsWholeAtOnce)
{
  Stream stream;
  const auto whole = stream.add(make(kAngles, 7));
  ASSERT_TRUE(whole);
  ASSERT_EQ(whole->size(), 1U);
  EXPECT_EQ(whole->front().counter, 7U);
  EXPECT_EQ(stream.received(), 1U);
}

TEST(Stream, AMomentInPartsWaitsForAllOfThem)
{
  Stream stream;
  EXPECT_FALSE(stream.add(make(kAngles, 1, 1, true))); /* in any order */
  const auto whole = stream.add(make(kAngles, 1, 0, false));
  ASSERT_TRUE(whole);
  EXPECT_EQ(whole->size(), 2U);
  EXPECT_FALSE(stream.add(make(kAngles, 2, 0, false)));
  EXPECT_FALSE(stream.add(make(kAngles, 3, 0, false))) << "2 is lost, and does not mix with 3";
  EXPECT_TRUE(stream.add(make(kAngles, 3, 1, true)));
  EXPECT_EQ(stream.received(), 2U);
}

TEST(Stream, TheSegmentsWaitForAllTheirTypes)
{
  const auto all = {DatagramType::POSE, DatagramType::LINEAR, DatagramType::ANGULAR};
  Stream stream;
  EXPECT_EQ(feed(stream, 1, {DatagramType::ANGULAR}), 0U) << "the first shows what comes";
  EXPECT_FALSE(stream.add(make(DatagramType::POSE, 2)));
  EXPECT_FALSE(stream.add(make(DatagramType::LINEAR, 2)));
  const auto whole = stream.add(make(DatagramType::ANGULAR, 2));
  ASSERT_TRUE(whole);
  EXPECT_EQ(whole->size(), 3U);
  EXPECT_EQ(feed(stream, 3, all), 1U);
  EXPECT_EQ(feed(stream, 4, {DatagramType::POSE, DatagramType::ANGULAR}), 0U) << "one is lost";
  EXPECT_EQ(feed(stream, 5, all), 1U);
}

TEST(Stream, SegmentsNeedAPoseOrBothMotions)
{
  Stream only_linear;
  Stream only_pose;
  Stream both;
  for (std::uint32_t i = 1; i <= 5; ++i) {
    EXPECT_EQ(feed(only_linear, i, {DatagramType::LINEAR}), 0U);
    EXPECT_EQ(feed(only_pose, i, {DatagramType::POSE}), i > 1 ? 1U : 0U);
    EXPECT_EQ(feed(both, i, {DatagramType::LINEAR, DatagramType::ANGULAR}), i > 1 ? 1U : 0U);
  }
}

TEST(Stream, ATypeThatIsSwitchedOffOrOnIsNoLossForLong)
{
  Stream stream;
  std::uint32_t counter = 0;
  const auto run = [&](const std::initializer_list<DatagramType> & types) {
    std::size_t count = 0;
    for (int i = 0; i < 20; ++i) {
      count += feed(stream, ++counter, types);
    }
    return count;
  };
  EXPECT_EQ(run({DatagramType::POSE, DatagramType::LINEAR, DatagramType::ANGULAR}), 19U);
  EXPECT_EQ(run({DatagramType::POSE}), 10U) << "after ten moments it is not expected any more";
  EXPECT_EQ(stream.types(), std::set<DatagramType>{DatagramType::POSE});
  EXPECT_EQ(run({DatagramType::POSE, DatagramType::LINEAR}), 20U);
  EXPECT_EQ(stream.types().size(), 2U);
}

TEST(Stream, WhatIsRepeatedIsNotNew)
{
  Stream stream;
  EXPECT_TRUE(stream.add(make(kAngles, 1)));
  EXPECT_FALSE(stream.add(make(kAngles, 1)));
  EXPECT_FALSE(stream.add(make(kAngles, 1)));
  EXPECT_EQ(stream.repeated(), 2U);
  EXPECT_EQ(stream.received(), 1U);
}

TEST(Stream, ALateDatagramIsLeftOutAndANewRecordingIsNot)
{
  Stream stream;
  EXPECT_TRUE(stream.add(make(kAngles, 500)));
  EXPECT_FALSE(stream.add(make(kAngles, 499)));
  EXPECT_TRUE(stream.add(make(kAngles, 501)));
  EXPECT_TRUE(stream.add(make(kAngles, 1))) << "far behind: it began again";
  EXPECT_TRUE(stream.add(make(kAngles, 60)));
  /* It begins again after a short time: that is only clear after a while. */
  std::size_t count = 0;
  for (std::uint32_t i = 0; i < 60; ++i) {
    count += stream.add(make(kAngles, i)) ? 1U : 0U;
  }
  EXPECT_EQ(count, 10U);
}

TEST(Stream, StepsOfTheCounterAreNoGaps)
{
  for (const std::uint32_t step : {1U, 2U, 4U}) {
    Stream stream;
    for (std::uint32_t i = 0; i < 100; ++i) {
      stream.add(make(kAngles, 500 + i * step));
    }
    EXPECT_EQ(stream.sent(), 100U) << step;
  }
}

TEST(Stream, KnowsHowManyWereSent)
{
  for (const std::uint32_t step : {1U, 4U}) {
    Stream stream;
    for (std::uint32_t i = 0; i < 100; ++i) {
      if (i != 30 && i != 50 && i != 51 && i != 52) {
        stream.add(make(kAngles, i * step));
      }
    }
    EXPECT_EQ(stream.received(), 96U) << step;
    EXPECT_EQ(stream.sent(), 100U) << step;
  }
}

TEST(Stream, ANewRecordingAndANewRateAreNoGaps)
{
  Stream stream;
  for (std::uint32_t i = 0; i < 20; ++i) {
    stream.add(make(kAngles, 9000 + i));
  }
  for (std::uint32_t i = 0; i < 20; ++i) {
    stream.add(make(kAngles, 4 * i));
  }
  EXPECT_EQ(stream.sent(), 40U);
}

}  // namespace
}  // namespace xsens_mvn_client
