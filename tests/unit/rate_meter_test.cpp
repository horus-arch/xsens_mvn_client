/**
 * @file rate_meter_test.cpp
 * @brief Tests the rate.
 */

#include "timing/rate_meter.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

namespace xsens_mvn_client::test
{
namespace
{

using std::chrono::milliseconds;

TEST(RateMeterTest, ItLooksAtTheLastTwoSeconds)
{
  RateMeter meter;
  const Clock::time_point start{milliseconds(1000)};
  EXPECT_TRUE(std::isnan(meter.rate(start))) << "nothing came yet";
  for (int i = 0; i < 50; ++i) { /* 5 samples each 50 ms */
    meter.add(start + i * milliseconds(50), 5);
  }
  EXPECT_TRUE(std::isnan(meter.rate(start + milliseconds(1900)))) << "too early";
  EXPECT_NEAR(meter.rate(start + milliseconds(2450)), 100.0, 2.6);
  EXPECT_NEAR(meter.rate(start + milliseconds(3450)), 50.0, 2.6) << "nothing came for 1 s";
  EXPECT_EQ(meter.rate(start + milliseconds(5000)), 0.0);
}

}  // namespace
}  // namespace xsens_mvn_client::test
