/**
 * @file stream.hpp
 * @brief Puts the datagrams of one moment together, for one kind of data.
 *
 * MVN sends one datagram for each type that is switched on, and splits one that is too large. All
 * of them have the counter of their moment. Only the segments have more than one type: a moment is
 * whole when all types are in that came with the moments before it. A moment that is not whole when
 * the next one begins is lost.
 *
 * MVN counts what it measures. When it streams slower than that, the counter goes up in steps, and
 * nothing is missing: one step is the smallest one of the last moments.
 */

#pragma once

#include <array>
#include <bitset>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string_view>
#include <vector>

#include "connection/datagram.hpp"
#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

/** @brief The names of the kinds, in the order of Kind: for Settings::critical and the report. */
inline constexpr std::array<std::string_view, kKinds> kKindNames{
  "segments", "joint_angles", "center_of_mass", "sensors", "points", "time_of_day"};

/**
 * @brief Finds the kind of data that a type of datagram belongs to.
 * @param type The type, with its number in the manual.
 * @return The kind, or nothing: the person, the size of the body, or a type that is not read.
 */
std::optional<Kind> kindOf(int type);

/**
 * @brief Names a type as the Network Streamer of MVN does.
 * @param type The type.
 * @return Its name, or nothing for a type that is not read.
 */
std::string_view nameInMvn(DatagramType type);

/** @brief One kind of data. */
class Stream
{
public:
  using Datagrams = std::vector<Datagram>; /**< all of one moment */

  /**
   * @brief Takes one datagram of this kind.
   * @param datagram The datagram.
   * @return All datagrams of its moment when it was the last one that was missing, or nothing.
   */
  std::optional<Datagrams> add(Datagram datagram);

  /**
   * @brief Counts the moments that arrived.
   * @return The number of moments.
   */
  [[nodiscard]] std::uint64_t received() const { return received_; }

  /**
   * @brief Counts the moments that MVN has sent, as its counter tells it.
   * @return The number of moments, also those that did not arrive, or not completely.
   */
  [[nodiscard]] std::uint64_t sent() const { return sent_; }

  /**
   * @brief Counts what came before: MVN repeats the last moment while it is paused.
   * @return The number of datagrams.
   */
  [[nodiscard]] std::uint64_t repeated() const { return repeated_; }

  /**
   * @brief Lists the types that come.
   * @return All that came with one of the last moments.
   */
  [[nodiscard]] std::set<DatagramType> types() const;

private:
  /** @brief The parts of one type that came for this moment. */
  struct Parts
  {
    std::bitset<128> seen;           /**< which parts */
    std::optional<std::size_t> last; /**< number of the last part, when it is known */
  };

  /**
   * @brief Checks if a datagram belongs to an earlier moment, whose turn is over.
   * @param counter Its counter.
   * @return False for the current moment, a newer one, or a counter that began again.
   */
  bool isLate(std::uint32_t counter);

  /**
   * @brief Checks if nothing more is expected for this moment.
   * @return True when it is whole.
   */
  [[nodiscard]] bool isWhole() const;

  /**
   * @brief Counts a moment that is whole, and what is missing before it.
   * @param counter Its counter.
   */
  void count(std::uint32_t counter);

  std::optional<std::uint32_t> counter_;          /**< of the current moment */
  std::uint64_t number_{0};                       /**< of the current moment, from 1 */
  bool is_open_{false};                           /**< it waits for more */
  Datagrams datagrams_;                           /**< what came for it */
  std::map<DatagramType, Parts> parts_;           /**< the same, by type */
  std::map<DatagramType, std::uint64_t> seen_in_; /**< number of the last moment with this type */
  std::size_t late_in_row_{0};                    /**< late datagrams since the last good one */

  std::uint64_t received_{0}; /**< moments that are whole */
  std::uint64_t repeated_{0}; /**< datagrams that came before */
  std::uint64_t sent_{0};
  std::optional<std::uint32_t> last_counter_; /**< of the last moment that was whole */
  std::deque<std::uint32_t> steps_;           /**< its last steps */
};

}  // namespace xsens_mvn_client
