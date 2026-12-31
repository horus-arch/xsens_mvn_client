/**
 * @file rate_meter.hpp
 * @brief Counts how many samples arrive per second.
 */

#pragma once

#include <cstddef>
#include <deque>
#include <optional>
#include <utility>

#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

/** @brief The rate over the last 2 s. */
class RateMeter
{
public:
  /**
   * @brief Counts a group of samples.
   * @param arrival When it arrived.
   * @param count How many samples it has.
   */
  void add(Clock::time_point arrival, std::size_t count);

  /**
   * @brief Finds the rate.
   * @param now The time now.
   * @return Samples per second; NaN in the first 2 s [Hz].
   */
  [[nodiscard]] double rate(Clock::time_point now) const;

private:
  std::optional<Clock::time_point> first_;
  std::deque<std::pair<Clock::time_point, std::size_t>> arrivals_; /**< the groups since then */
};

}  // namespace xsens_mvn_client
