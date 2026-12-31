/**
 * @file rate_meter.cpp
 * @brief Counts how many samples arrive per second.
 */

#include "timing/rate_meter.hpp"

#include <chrono>

namespace xsens_mvn_client
{
namespace
{

/** @brief It looks at so much time. A radio is late now and then: with 1 s the rate seems low. */
constexpr std::chrono::duration<double> kWindow{2.0};

}  // namespace

void RateMeter::add(Clock::time_point arrival, std::size_t count)
{
  first_ = first_.value_or(arrival);
  arrivals_.emplace_back(arrival, count);
  while (arrival - arrivals_.front().first > kWindow) {
    arrivals_.pop_front();
  }
}

double RateMeter::rate(Clock::time_point now) const
{
  if (!first_ || now - *first_ < kWindow) {
    return kNaN;
  }
  std::size_t samples = 0;
  for (const auto & [arrival, count] : arrivals_) {
    samples += now - arrival < kWindow ? count : 0;
  }
  return static_cast<double>(samples) / kWindow.count();
}

}  // namespace xsens_mvn_client
