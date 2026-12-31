/**
 * @file sample_clock.cpp
 * @brief Finds the time of each sample, for a device that does not know the time of the computer.
 */

#include "timing/sample_clock.hpp"

#include <algorithm>
#include <chrono>

namespace xsens_mvn_client
{
namespace
{

using std::chrono::duration_cast;
using std::chrono::microseconds;
using std::chrono::milliseconds;

constexpr double kFaster = 1.06;         /**< counts so much faster, to come back to the arrival */
constexpr milliseconds kMostBehind{300}; /**< further behind the arrival: it was not counted */
constexpr microseconds kShortestStep{100}; /**< between two samples that arrived together */

}  // namespace

Clock::time_point SampleClock::stamp(
  Clock::duration passed, Clock::time_point arrival, Clock::duration later)
{
  Clock::time_point time = arrival;
  if (source_ == TimeSource::ESTIMATE) {
    /* It was measured before it arrived. A late arrival does not count: then the time goes on from
     * the last sample. */
    time -= later;
    if (last_) {
      const Clock::time_point counted = *last_ + duration_cast<Clock::duration>(passed * kFaster);
      time = time - counted > kMostBehind ? time : std::min(time, counted);
    }
  }
  if (last_) {
    time = std::max(time, *last_ + duration_cast<Clock::duration>(kShortestStep));
  }
  last_ = time;
  return time;
}

}  // namespace xsens_mvn_client
