/**
 * @file types.hpp
 * @brief What goes in and out of the client: settings, data, errors, reports.
 *
 * All values are in SI units and rad. A value that is missing is NaN.
 */

#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace xsens_mvn_client
{

using Clock = std::chrono::steady_clock;  /**< the clock of all data */
using Vector3 = std::array<double, 3>;    /**< x, y, z */
using Quaternion = std::array<double, 4>; /**< w, x, y, z */

inline constexpr double kNaN = std::numeric_limits<double>::quiet_NaN(); /**< a missing value */

/* -- Errors ------------------------------------------------------------------------------------ */

/** @brief What went wrong. */
enum class ErrorCode : std::uint8_t
{
  NONE,

  /* connect() */
  BAD_SETTINGS,    /**< a setting has a value that is not possible */
  PORT_IN_USE,     /**< another program listens on this port */
  NOTHING_ARRIVES, /**< nothing arrives on the port */
  WRONG_DATA,      /**< something arrives, but it is not from MVN */
  NOT_STREAMED,    /**< MVN sends, but not this person, or not all that is wanted */

  /* while the data comes, see Client::onError() */
  SILENT,    /**< something critical, or all, does not come any more; it can come back */
  PAUSED,    /**< MVN sends the same moment again and again; it can go on */
  LINK_LOST, /**< the network port has failed: connect again */

  /* a call that is not possible now */
  NOT_CONNECTED,     /**< it needs a connection */
  ALREADY_CONNECTED, /**< it needs a client that is free: call disconnect() first */
  WRONG_THREAD,      /**< it waits, so it is not possible inside a callback */
  CANCELLED,         /**< disconnect() ended it */

  /* the remote control: addMarker(), startRecording(), stopRecording(), ask() */
  NO_ANSWER,     /**< the remote control of MVN does not answer */
  REFUSED,       /**< MVN did not do it */
  NOT_RECORDING, /**< a marker needs a recording that runs */
};

/** @brief An error, or nothing: as a condition it is true when there is an error. */
struct Error
{
  ErrorCode code{ErrorCode::NONE}; /**< what went wrong, for a program */
  std::string message;             /**< what went wrong and what to do, for a person */

  /** @brief Checks for an error. */
  explicit operator bool() const { return code != ErrorCode::NONE; }
};

/* -- Settings ---------------------------------------------------------------------------------- */

/** @brief How the time of the data is found. */
enum class TimeSource : std::uint8_t
{
  ESTIMATE, /**< when it was measured, as well as the clock of MVN and the arrivals tell it */
  ARRIVAL,  /**< when it arrived */
};

/** @brief All settings of the client. What is wanted from MVN is said by the callbacks. */
struct Settings
{
  int port{9763};                 /**< the one typed in the Network Streamer of MVN */
  std::string address{"0.0.0.0"}; /**< the network card to listen on; this one means all */
  int character{0};               /**< which person, when MVN streams several */

  std::chrono::milliseconds connect_timeout{8000}; /**< longest wait for all that is wanted */
  std::chrono::milliseconds lost_timeout{1000};    /**< a kind is lost after so long without it */

  /**
   * @brief What must come: "all", "none", or some of the kinds that are wanted: "segments",
   * "joint_angles", "center_of_mass", "sensors", "points", "time_of_day".
   *
   * Without it connect() fails. When it is lost later, it is an error. What is not critical is only a
   * warning in report(). Without any data it is always an error, also in a pause of MVN.
   */
  std::vector<std::string> critical{"all"};

  TimeSource time_source{TimeSource::ESTIMATE}; /**< how the time of the data is found */

  double magnetic_unit{0.0}; /**< what 1 of the magnetometers is [T]; 0: magnetic_field is NaN */

  int remote_port{6004}; /**< the one of the Remote Control in the preferences of MVN */

  /**
   * @brief Where the Remote Control is asked. Empty: at the computer that sends the data.
   *
   * MVN also answers a question to its whole network, as 192.168.1.255. This helps when its
   * computer has several addresses, or does not answer at its own one.
   */
  std::string remote_address;
};

/**
 * @brief Finds a setting with a value that is not possible. connect() does this too.
 * @param settings The settings.
 * @return BAD_SETTINGS with the name of the setting and what is possible, or nothing.
 */
[[nodiscard]] Error check(const Settings & settings);

/* -- Data -------------------------------------------------------------------------------------- */

/**
 * @brief The kinds of data. MVN sends each one by itself, and each has its own callback. All that
 * belongs to one moment has the same time.
 */
enum class Kind : std::uint8_t
{
  SEGMENTS,       /**< where the segments of the body are, and how they move */
  JOINT_ANGLES,   /**< the angles between them */
  CENTER_OF_MASS, /**< of the whole body */
  SENSORS,        /**< what the sensors of the suit measure */
  POINTS,         /**< points on the body, as optical markers */
  TIME_OF_DAY,    /**< on the computer with MVN */
};

inline constexpr std::size_t kKinds = 6;

/** @brief When something was measured. Every kind of data begins with it. */
struct Moment
{
  Clock::time_point time; /**< see TimeSource; how long MVN itself needs is not known */
};

/** @brief Pose and motion of one segment, in the fixed frame of MVN: z up. */
struct Segment
{
  std::string_view name;              /**< as `right_lower_leg`; it lives as long as the program */
  Vector3 position{kNaN, kNaN, kNaN}; /**< of its origin [m] */
  Quaternion orientation{kNaN, kNaN, kNaN, kNaN}; /**< standing, arms down: x front, y left, z up */
  Vector3 velocity{kNaN, kNaN, kNaN};             /**< of its origin [m/s] */
  Vector3 angular_velocity{kNaN, kNaN, kNaN};     /**< [rad/s] */
  Vector3 acceleration{kNaN, kNaN, kNaN};         /**< of its origin, no gravity [m/s^2] */
  Vector3 angular_acceleration{kNaN, kNaN, kNaN}; /**< [rad/s^2] */
};

/**
 * @brief The segments at one moment. When MVN sends only the pose, all that is about motion is NaN.
 * Props and fingers come only together with the pose, see the README.
 */
struct Segments : Moment
{
  std::vector<Segment> body;  /**< always 23, from the pelvis on */
  std::vector<Segment> props; /**< things in the hands, `prop_1` to `prop_4`, in the axes of MVN */
  std::vector<Segment> fingers; /**< none, or 40: `left_carpus` ... `right_fifth_distal_phalange` */
};

/** @brief The three angles of one joint. Standing with the arms down all are zero. */
struct Joint
{
  std::string_view name;   /**< as `right_knee`; it lives as long as the program */
  double sagittal{kNaN};   /**< flexion; ankle and toes: up; trunk: to the front [rad] */
  double frontal{kNaN};    /**< abduction; trunk: to the right [rad] */
  double transverse{kNaN}; /**< internal rotation; trunk: to the left [rad] */
};

/** @brief The joint angles at one moment. */
struct JointAngles : Moment
{
  std::vector<Joint> joints; /**< always 22, from `l5_s1` on */

  /**
   * @brief None, or 6 angles that belong to no joint, as `pelvis_t8`: between two segments that are
   * no neighbours, or between one and the upright. They keep the zero and the signs of MVN.
   */
  std::vector<Joint> ergonomic;
};

/** @brief The center of mass of the whole body, in the fixed frame of MVN. */
struct CenterOfMass : Moment
{
  Vector3 position{kNaN, kNaN, kNaN};     /**< [m] */
  Vector3 velocity{kNaN, kNaN, kNaN};     /**< NaN when MVN is too old to send it [m/s] */
  Vector3 acceleration{kNaN, kNaN, kNaN}; /**< the same [m/s^2] */
};

/**
 * @brief What one sensor of the suit measured. The first three vectors are along its own axes.
 *
 * The manual of Xsens has neither acceleration nor angular velocity here, its own driver reads
 * both: they are NaN when MVN does not send them, or only zeros, as from some recordings.
 */
struct Sensor
{
  std::string_view segment;                       /**< the segment it is on, as `right_foot` */
  Vector3 acceleration{kNaN, kNaN, kNaN};         /**< with gravity: up when at rest [m/s^2] */
  Vector3 angular_velocity{kNaN, kNaN, kNaN};     /**< [rad/s] */
  Vector3 magnetic_field{kNaN, kNaN, kNaN};       /**< needs Settings::magnetic_unit [T] */
  Quaternion orientation{kNaN, kNaN, kNaN, kNaN}; /**< of the sensor in the frame of MVN */
  Vector3 free_acceleration{kNaN, kNaN, kNaN};    /**< in the frame of MVN, no gravity [m/s^2] */
};

/** @brief The sensors of the suit at one moment. */
struct Sensors : Moment
{
  std::vector<Sensor> sensors; /**< only those that are there */
};

/** @brief A point on the body, as an optical marker would show it. */
struct Point
{
  std::string_view segment;           /**< the segment it is on */
  int number{0};                      /**< its number on that segment, see the manual of Xsens */
  Vector3 position{kNaN, kNaN, kNaN}; /**< in the fixed frame of MVN, z up [m] */
};

/** @brief The points on the body at one moment. */
struct Points : Moment
{
  std::vector<Point> points; /**< 38 to 46 of them */
};

/** @brief The time of day on the computer with MVN, for the files that it writes. */
struct TimeOfDay : Moment
{
  std::chrono::milliseconds since_midnight{0}; /**< the time of day */
};

/* -- State of the stream ----------------------------------------------------------------------- */

/** @brief How well it works. */
enum class Health : std::uint8_t
{
  GOOD,    /**< it works */
  WARNING, /**< it works, but a person should look at it */
  ERROR,   /**< there is no data, or something critical does not come */
};

/** @brief How well one kind of data arrives. The numbers count since connect(). */
struct StreamReport
{
  Kind kind{Kind::SEGMENTS}; /**< which one */
  std::string_view name;     /**< the same as a word, as in Settings::critical */
  bool is_wanted{false};     /**< it has a callback */
  bool is_here{false};       /**< it comes */
  double rate{kNaN};         /**< per second, over the last 2 s; NaN before [Hz] */
  double age{kNaN};          /**< time since the last one arrived [s] */
  std::uint64_t received{0}; /**< moments that arrived */
  double arrived{kNaN};      /**< part of what MVN has sent in the last 2 s, 0 to 1 */
};

/** @brief How well all of it works. The numbers count since connect(). */
struct Report
{
  Health health{Health::ERROR};      /**< good, or not */
  std::string message;               /**< why, in a short sentence */
  std::string warning;               /**< the part of it that a person should look at, or nothing */
  double rate{kNaN};                 /**< the lowest one of all that is wanted and comes [Hz] */
  std::uint64_t unreadable{0};       /**< datagrams that are not from MVN, or have a wrong length */
  std::uint64_t callback_errors{0};  /**< exceptions that came out of your callbacks */
  std::string callback_error;        /**< text of the last one */
  std::vector<StreamReport> streams; /**< one for each Kind, in that order */
};

/** @brief Who the person is, as typed in MVN. */
struct Person
{
  std::string name;
  std::string suit;  /**< the number of the suit */
  std::string color; /**< as RRGGBB */
};

/** @brief Where a segment begins: the person stands straight, with the arms out to the sides. */
struct ScaleSegment
{
  std::string name;                 /**< as MVN calls it */
  Vector3 origin{kNaN, kNaN, kNaN}; /**< in the fixed frame of MVN [m] */
};

/** @brief A point that belongs to a segment, as the side of an ankle. */
struct ScalePoint
{
  int segment{0};                   /**< the number of the segment, from 1 */
  int number{0};                    /**< its number on that segment */
  std::string name;                 /**< as MVN calls it */
  std::uint32_t flags{0};           /**< what kind of point it is; Xsens does not describe it */
  Vector3 offset{kNaN, kNaN, kNaN}; /**< from the origin of the segment [m] */
};

/** @brief The size of the body. */
struct BodyScale
{
  std::vector<ScaleSegment> segments; /**< in the order of MVN */
  std::vector<ScalePoint> points;     /**< all that have come so far: MVN sends them bit by bit */
};

/** @brief What MVN streams, also what nobody wants. */
struct StreamInfo
{
  std::string sender;          /**< address of the computer with MVN; empty: nothing came yet */
  std::vector<int> characters; /**< the persons and objects in the stream */
  std::vector<int> types;      /**< the types of datagram, with the numbers of the manual */
  Person person;               /**< empty when MVN does not send it */
  BodyScale scale;             /**< the same */
};

/* -- Remote control ---------------------------------------------------------------------------- */

using Attributes = std::map<std::string, std::string>; /**< name and value of each attribute */

}  // namespace xsens_mvn_client
