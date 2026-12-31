/**
 * @file sample_clock.hpp
 * @brief Finds the time of each sample, for a device that does not know the time of the computer.
 */

#pragma once

#include <optional>

#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

/** @brief The time of one sample after the other. Each one is later than the one before. */
class SampleClock
{
public:
  /**
   * @brief Makes a clock that has seen nothing yet.
   * @param source How it finds the time.
   */
  explicit SampleClock(TimeSource source) : source_(source) {}

  /**
   * @brief Finds the time of the next sample.
   * @param passed The time since the last sample, as the device counts it.
   * @param arrival When the sample arrived.
   * @param later So much later the last one of its group was measured: 0 when it came alone.
   * @return Its time.
   */
  [[nodiscard]] Clock::time_point stamp(
    Clock::duration passed, Clock::time_point arrival, Clock::duration later = {});

private:
  TimeSource source_;
  std::optional<Clock::time_point> last_; /**< the time of the last sample */
};

}  // namespace xsens_mvn_client
