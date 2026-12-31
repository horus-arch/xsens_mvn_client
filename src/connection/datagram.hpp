/**
 * @file datagram.hpp
 * @brief From the bytes of MVN to numbers: the only file that knows its protocol.
 *
 * A datagram, numbers with the high byte first:
 *
 * | Bytes | Content |
 * |---|---|
 * | 6 | `MXTP` and the type as two digits |
 * | 4 | counter |
 * | 1 | which part of the moment, from 0; the high bit marks the last part |
 * | 1 | number of items |
 * | 4 | time code: the clock of MVN [ms] |
 * | 1 | character: which person |
 * | 3 | body segments, props, segments of the fingers: right only in type 02 |
 * | 2 | reserved |
 * | 2 | size of the items in bytes; 0 in old versions |
 *
 * Then the items, each with its numbers as 32 bits: first the identifiers, then the values.
 *
 * | Type | Identifiers | Values |
 * |---|---|---|
 * | 02 pose | segment | position [m], orientation w x y z |
 * | 03 points | point | position, y up [m] |
 * | 20 joint angles | point on the parent, point on the child | about x, y, z [deg] |
 * | 21 linear motion | segment | position [m], velocity [m/s], acceleration [m/s^2] |
 * | 22 angular motion | segment | orientation, angular velocity [rad/s], acceleration [rad/s^2] |
 * | 23 sensors | segment | orientation, free acceleration [m/s^2], and see below |
 * | 24 center of mass | none | position [m], and in newer versions velocity and acceleration |
 *
 * After the free acceleration, a sensor has only the magnetic field in the manual, 44 bytes. The
 * driver of Xsens itself reads 68 bytes: acceleration [m/s^2], angular velocity [rad/s], magnetic
 * field. Both are read, and what is not there is NaN. No recording has shown yet which one is true.
 *
 * | Type | Content |
 * |---|---|
 * | 12 person | lines of text, `<what>:<text>` |
 * | 13 size of the body | the segments, then the points; each with its name |
 * | 25 time of day | `HH:MM:SS.mmm`; MVN 2026 writes the length in front, the manual does not |
 *
 * The manual of Xsens says that positions are in cm. Only the points (03) are: MVN sends all others
 * in meters.
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

using Bytes = std::vector<std::uint8_t>; /**< what comes from the network */

/** @brief The types of datagram that are read. The others are only noted. */
enum class DatagramType : std::uint8_t
{
  POSE = 2,            /**< position and orientation of the segments */
  POINTS = 3,          /**< points on the body */
  PERSON = 12,         /**< name of the person */
  SCALE = 13,          /**< size of the body */
  JOINT_ANGLES = 20,   /**< angles of the joints */
  LINEAR = 21,         /**< position, velocity and acceleration of the segments */
  ANGULAR = 22,        /**< orientation and angular motion of the segments */
  SENSORS = 23,        /**< the sensors of the suit */
  CENTER_OF_MASS = 24, /**< center of mass of the body */
  TIME_OF_DAY = 25,    /**< time of day where MVN runs */
};

/**
 * @brief One segment, joint, point, sensor or center of mass, as the numbers in the datagram. The
 * time of day is one item too, with the milliseconds since midnight.
 */
struct Item
{
  std::uint32_t id{0};             /**< number of the segment, or point on the parent */
  std::uint32_t child{0};          /**< point on the child, only for a joint */
  std::array<double, 16> values{}; /**< the values, in the order of the table; NaN after the last */
};

/** @brief One datagram. */
struct Datagram
{
  int type{0}; /**< number of the manual; 0: it is not from MVN */
  std::uint32_t counter{0};
  std::uint8_t part{0}; /**< which part of the moment, from 0 */
  bool is_last{false};
  std::uint32_t time_code{0}; /**< clock of MVN [ms] */
  int character{0};           /**< which person */
  std::size_t body{0};        /**< body segments; right only in POSE */
  std::size_t props{0};       /**< props; right only in POSE */
  std::size_t fingers{0};     /**< segments of the fingers; right only in POSE */
  std::vector<Item> items;    /**< empty for a type that has none, or is not read */
  Bytes content;              /**< the bytes after the header, of PERSON and SCALE */
};

/**
 * @brief Reads one datagram.
 * @param bytes The bytes.
 * @param datagram Gets the content.
 * @return False when it is not from MVN, or when its length does not fit its content.
 */
bool read(const Bytes & bytes, Datagram & datagram);

/**
 * @brief Reads who the person is. Lines that are not known are passed over.
 * @param content The bytes of a datagram of the type PERSON.
 * @param person Gets what is in it.
 */
void readPerson(const Bytes & content, Person & person);

/**
 * @brief Reads the size of the body. MVN sends it bit by bit, so it is added to what is known.
 * @param content The bytes of a datagram of the type SCALE.
 * @param scale Gets what is in it; a point that was known gets its new place.
 * @return False when the length does not fit: then `scale` is as before.
 */
bool readScale(const Bytes & content, BodyScale & scale);

}  // namespace xsens_mvn_client
