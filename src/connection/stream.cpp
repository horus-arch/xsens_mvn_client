/**
 * @file stream.cpp
 * @brief Puts the datagrams of one moment together, for one kind of data.
 */

#include "connection/stream.hpp"

#include <algorithm>
#include <utility>

namespace xsens_mvn_client
{
namespace
{

constexpr std::uint64_t kRemember = 10;    /**< a type is expected for so many moments */
constexpr std::size_t kSteps = 10;         /**< one of the last so many steps has no gap */
constexpr std::uint32_t kLateSteps = 100;  /**< a counter that is lower by more began again */
constexpr std::size_t kLateDatagrams = 50; /**< so many late ones in a row: it began again too */

}  // namespace

std::optional<Kind> kindOf(int type)
{
  switch (static_cast<DatagramType>(type)) {
    case DatagramType::POSE:
    case DatagramType::LINEAR:
    case DatagramType::ANGULAR:
      return Kind::SEGMENTS;
    case DatagramType::JOINT_ANGLES:
      return Kind::JOINT_ANGLES;
    case DatagramType::CENTER_OF_MASS:
      return Kind::CENTER_OF_MASS;
    case DatagramType::SENSORS:
      return Kind::SENSORS;
    case DatagramType::POINTS:
      return Kind::POINTS;
    case DatagramType::TIME_OF_DAY:
      return Kind::TIME_OF_DAY;
    case DatagramType::PERSON:
    case DatagramType::SCALE:
      break;
  }
  return std::nullopt;
}

std::string_view nameInMvn(DatagramType type)
{
  switch (type) {
    case DatagramType::POSE:
      return "Position + Orientation (Quaternion)";
    case DatagramType::LINEAR:
      return "Linear Segment Kinematics";
    case DatagramType::ANGULAR:
      return "Angular Segment Kinematics";
    case DatagramType::JOINT_ANGLES:
      return "Joint Angles";
    case DatagramType::CENTER_OF_MASS:
      return "Center of Mass";
    case DatagramType::SENSORS:
      return "Motion Tracker Kinematics";
    case DatagramType::POINTS:
      return "Virtual Optical Marker Set";
    case DatagramType::TIME_OF_DAY:
      return "Time Code";
    case DatagramType::PERSON:
    case DatagramType::SCALE:
      break;
  }
  return {};
}

std::optional<Stream::Datagrams> Stream::add(Datagram datagram)
{
  if (isLate(datagram.counter)) {
    return std::nullopt;
  }
  if (!counter_ || datagram.counter != *counter_) {
    counter_ = datagram.counter;
    ++number_;
    is_open_ = true;
    datagrams_.clear();
    parts_.clear();
  }

  const auto type = static_cast<DatagramType>(datagram.type);
  Parts & parts = parts_[type];
  if (parts.seen.test(datagram.part)) {
    ++repeated_;
    return std::nullopt;
  }
  parts.seen.set(datagram.part);
  if (datagram.is_last) {
    parts.last = datagram.part;
  }
  seen_in_[type] = number_;
  if (!is_open_) {
    return std::nullopt; /* a type that was not expected: it counts from the next moment on */
  }
  datagrams_.push_back(std::move(datagram));
  if (!isWhole()) {
    return std::nullopt;
  }
  is_open_ = false;
  count(*counter_);
  return std::exchange(datagrams_, {});
}

std::set<DatagramType> Stream::types() const
{
  std::set<DatagramType> types;
  for (const auto & [type, number] : seen_in_) {
    if (number_ - number <= kRemember) {
      types.insert(type);
    }
  }
  return types;
}

bool Stream::isLate(std::uint32_t counter)
{
  const bool is_late = counter_ && counter < *counter_ && *counter_ - counter <= kLateSteps &&
                       late_in_row_ < kLateDatagrams;
  late_in_row_ = is_late ? late_in_row_ + 1 : 0;
  return is_late;
}

bool Stream::isWhole() const
{
  const std::set<DatagramType> expected = types();
  if (kindOf(static_cast<int>(*expected.begin())) == Kind::SEGMENTS) {
    const bool has_all =
      expected.count(DatagramType::POSE) > 0 ||
      (expected.count(DatagramType::LINEAR) > 0 && expected.count(DatagramType::ANGULAR) > 0);
    if (number_ < 2 || !has_all) { /* the first moment only shows which types come */
      return false;
    }
  }
  return std::all_of(expected.begin(), expected.end(), [this](DatagramType type) {
    const auto found = parts_.find(type);
    return found != parts_.end() && found->second.last &&
           found->second.seen.count() == *found->second.last + 1;
  });
}

void Stream::count(std::uint32_t counter)
{
  ++received_;
  if (last_counter_ && counter > *last_counter_) {
    steps_.push_back(counter - *last_counter_);
    if (steps_.size() > kSteps) {
      steps_.pop_front();
    }
    sent_ += steps_.back() / *std::min_element(steps_.begin(), steps_.end());
  } else { /* the first one, or the counter began again */
    steps_.clear();
    ++sent_;
  }
  last_counter_ = counter;
}

}  // namespace xsens_mvn_client
