/**
 * @file mvn_clock.cpp
 * @brief Finds the time of each moment from the clock of MVN.
 */

#include "timing/mvn_clock.hpp"

#include <algorithm>
#include <cstddef>

namespace xsens_mvn_client
{
namespace
{

using std::chrono::milliseconds;

constexpr std::size_t kRemember = 16;    /**< so many moments are known */
constexpr std::uint32_t kMostLate = 100; /**< the network can bring a datagram so late [ms] */

}  // namespace

Clock::time_point MvnClock::stamp(
  std::uint32_t counter, std::uint32_t time_code, Clock::time_point arrival)
{
  const auto known = std::find_if(recent_.rbegin(), recent_.rend(), [&](const Known & moment) {
    return moment.counter == counter && moment.time_code == time_code;
  });
  if (known != recent_.rend()) {
    return known->time;
  }
  Known moment{counter, time_code, arrival, arrival};
  if (recent_.empty()) {
    moment.time = clock_.stamp({}, arrival);
  } else {
    const Known & last = recent_.back();
    if (time_code < last.time_code && last.time_code - time_code <= kMostLate) {
      if (source_ == TimeSource::ESTIMATE) {
        moment.time = last.time - milliseconds(last.time_code - time_code);
      }
      recent_.insert(recent_.end() - 1, moment); /* the newest one stays the last */
      return moment.time;
    }
    const Clock::duration passed = time_code > last.time_code
                                     ? milliseconds(time_code - last.time_code)
                                     : arrival - last.arrival; /* it stands still, or began again */
    moment.time = clock_.stamp(passed, arrival);
  }
  recent_.push_back(moment);
  if (recent_.size() > kRemember) {
    recent_.pop_front();
  }
  return moment.time;
}

}  // namespace xsens_mvn_client
