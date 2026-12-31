/**
 * @file mvn_clock.hpp
 * @brief Finds the time of each moment from the clock of MVN.
 */

#pragma once

#include <cstdint>
#include <deque>

#include "timing/sample_clock.hpp"
#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

/**
 * @brief Gives each moment its time. All datagrams of one moment get the same.
 *
 * MVN writes its own clock into each datagram, in ms. It begins again with every recording and every
 * round of a playback, and stops in a pause: then the arrival counts.
 */
class MvnClock
{
public:
  /**
   * @brief Makes the clock.
   * @param source How the time is found.
   */
  explicit MvnClock(TimeSource source) : source_(source), clock_(source) {}

  /**
   * @brief Finds the time of a datagram.
   * @param counter Its counter.
   * @param time_code What the clock of MVN showed [ms].
   * @param arrival When it arrived.
   * @return Its time.
   */
  Clock::time_point stamp(
    std::uint32_t counter, std::uint32_t time_code, Clock::time_point arrival);

private:
  /** @brief One moment that has come. */
  struct Known
  {
    std::uint32_t counter{0};
    std::uint32_t time_code{0}; /**< its time in MVN [ms] */
    Clock::time_point arrival;  /**< when its first datagram arrived */
    Clock::time_point time;
  };

  TimeSource source_;
  SampleClock clock_;
  std::deque<Known> recent_; /**< the last moments; the newest is the last one */
};

}  // namespace xsens_mvn_client
