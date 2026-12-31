/**
 * @file body.hpp
 * @brief From the numbers, axes and signs of MVN to the names, axes and signs of the body.
 *
 * In the body a person stands with the arms down, and every segment has x to the front, y to the
 * left and z up. MVN does the same with the arms stretched out to the sides, and counts the angles
 * of some joints in another way. The formulas agree with the segments that MVN sends itself: the
 * angles between those give the same numbers.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <set>
#include <vector>

#include "connection/datagram.hpp"
#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

inline constexpr std::size_t kSegments = 23; /**< segments of the body, without fingers and props */

/**
 * @brief Turns the datagrams of one moment into its data. A thing gets its name from its number in
 * the datagram, never from its place in it. What has no name is left out.
 *
 * It fills everything but the Moment: that is the job of the client.
 */
class Body
{
public:
  using Datagrams = std::vector<Datagram>; /**< all of one kind and one moment, in any order */

  /**
   * @brief Makes the segments. The number of a prop or a finger has no fixed meaning: a pose says
   * how many there are of each, so it is learned here from the poses.
   * @param datagrams Of the types POSE, LINEAR and ANGULAR.
   * @return The segments.
   */
  Segments segments(const Datagrams & datagrams);

  /**
   * @brief Makes the joint angles.
   * @param datagrams Of the type JOINT_ANGLES.
   * @return The angles.
   */
  static JointAngles jointAngles(const Datagrams & datagrams);

  /**
   * @brief Makes the center of mass.
   * @param datagrams Of the type CENTER_OF_MASS.
   * @return The center of mass.
   */
  static CenterOfMass centerOfMass(const Datagrams & datagrams);

  /**
   * @brief Makes the sensors of the suit.
   * @param datagrams Of the type SENSORS.
   * @param magnetic_unit What 1 of the magnetometers is [T]; 0: not known.
   * @return The sensors.
   */
  static Sensors sensors(const Datagrams & datagrams, double magnetic_unit);

  /**
   * @brief Makes the points on the body.
   *
   * The joint angles count 256 for each segment. For the points the manual says 100. There is no
   * recording that shows which one is true, but a number below 256 can only be of the second kind.
   * @param datagrams Of the type POINTS.
   * @return The points.
   */
  static Points points(const Datagrams & datagrams);

  /**
   * @brief Makes the time of day.
   * @param datagrams Of the type TIME_OF_DAY.
   * @return The time of day.
   */
  static TimeOfDay timeOfDay(const Datagrams & datagrams);

private:
  /**
   * @brief Learns which numbers the props and the fingers have: first the body, then the props, the
   * left hand and the right hand.
   * @param pose A datagram of the type POSE.
   */
  void learn(const Datagram & pose);

  /**
   * @brief Finds the segment that a number belongs to.
   * @param segments Has the segments.
   * @param id The number.
   * @return The segment, or nothing when it has no name.
   */
  Segment * find(Segments & segments, std::uint32_t id) const;

  std::size_t body_{0}; /**< segments of the body */
  std::size_t props_{0};
  std::size_t fingers_{0};      /**< segments of the fingers */
  std::set<std::uint32_t> ids_; /**< the numbers behind the body, as far as they are known */
};

}  // namespace xsens_mvn_client
