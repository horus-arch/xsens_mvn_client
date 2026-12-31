/**
 * @file body.cpp
 * @brief From the numbers, axes and signs of MVN to the names, axes and signs of the body.
 */

#include "sensors/body.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <string_view>
#include <utility>

namespace xsens_mvn_client
{
namespace
{

constexpr std::uint32_t kPointsPerSegment = 256; /**< a point is 256 * segment + its number */
constexpr std::uint32_t kPointsInManual = 100;   /**< the manual says this for the type 03 */
constexpr double kCentimeter = 0.01;             /**< the unit of the points, as [m] */

constexpr std::size_t kJoints = 22;         /**< joints of the body */
constexpr std::size_t kFingerSegments = 40; /**< of both hands, with one wrist bone each */
constexpr std::size_t kErgonomicAngles = 6; /**< angles that belong to no joint */
constexpr std::size_t kMostProps = 4;       /**< things that MVN can follow */

/** @brief The segments, as in human_msgs/Segment. Number i of MVN is entry i - 1. */
constexpr std::array<std::string_view, kSegments> kSegmentNames{
  "pelvis",
  "l5",
  "l3",
  "t12",
  "t8",
  "neck",
  "head",
  "right_shoulder",
  "right_upper_arm",
  "right_forearm",
  "right_hand",
  "left_shoulder",
  "left_upper_arm",
  "left_forearm",
  "left_hand",
  "right_upper_leg",
  "right_lower_leg",
  "right_foot",
  "right_toe",
  "left_upper_leg",
  "left_lower_leg",
  "left_foot",
  "left_toe"};

/** @brief The number of the segment before each segment, from the pelvis on; 0: none. */
constexpr std::array<std::uint32_t, kSegments> kParentSegments{
  0, 1, 2, 3, 4, 5, 6, 5, 8, 9, 10, 5, 12, 13, 14, 1, 16, 17, 18, 1, 20, 21, 22};

/** @brief The joints. Entry i is the one between segment i + 2 and the segment before it. */
constexpr std::array<std::string_view, kJoints> kJointNames{
  "l5_s1",         "l4_l3",          "l1_t12",         "t9_t8",       "t1_c7",
  "c1_head",       "right_clavicle", "right_shoulder", "right_elbow", "right_wrist",
  "left_clavicle", "left_shoulder",  "left_elbow",     "left_wrist",  "right_hip",
  "right_knee",    "right_ankle",    "right_toe",      "left_hip",    "left_knee",
  "left_ankle",    "left_toe"};

/** @brief The angles that belong to no joint, and the numbers of their two segments. */
constexpr std::array<
  std::pair<std::string_view, std::pair<std::uint32_t, std::uint32_t>>, kErgonomicAngles>
  kErgonomic{
    {{"t8_head", {5, 7}},
     {"t8_left_upper_arm", {5, 13}},
     {"t8_right_upper_arm", {5, 9}},
     {"pelvis_t8", {1, 5}},
     {"vertical_pelvis", {1, 1}},
     {"vertical_t8", {1, 5}}}}; /* the second time with the same pair */

/** @brief The props. */
constexpr std::array<std::string_view, kMostProps> kPropNames{
  "prop_1", "prop_2", "prop_3", "prop_4"};

/** @brief The segments of the fingers: the left hand, then the right one. */
constexpr std::array<std::string_view, kFingerSegments> kFingerNames{
  "left_carpus",
  "left_first_metacarpal",
  "left_first_proximal_phalange",
  "left_first_distal_phalange",
  "left_second_metacarpal",
  "left_second_proximal_phalange",
  "left_second_middle_phalange",
  "left_second_distal_phalange",
  "left_third_metacarpal",
  "left_third_proximal_phalange",
  "left_third_middle_phalange",
  "left_third_distal_phalange",
  "left_fourth_metacarpal",
  "left_fourth_proximal_phalange",
  "left_fourth_middle_phalange",
  "left_fourth_distal_phalange",
  "left_fifth_metacarpal",
  "left_fifth_proximal_phalange",
  "left_fifth_middle_phalange",
  "left_fifth_distal_phalange",
  "right_carpus",
  "right_first_metacarpal",
  "right_first_proximal_phalange",
  "right_first_distal_phalange",
  "right_second_metacarpal",
  "right_second_proximal_phalange",
  "right_second_middle_phalange",
  "right_second_distal_phalange",
  "right_third_metacarpal",
  "right_third_proximal_phalange",
  "right_third_middle_phalange",
  "right_third_distal_phalange",
  "right_fourth_metacarpal",
  "right_fourth_proximal_phalange",
  "right_fourth_middle_phalange",
  "right_fourth_distal_phalange",
  "right_fifth_metacarpal",
  "right_fifth_proximal_phalange",
  "right_fifth_middle_phalange",
  "right_fifth_distal_phalange"};

/**
 * @brief Makes a list with an entry for each name, and no values.
 * @param names The names.
 * @param count How many of them.
 * @return The list.
 */
template <typename Entry, std::size_t kSize>
std::vector<Entry> named(const std::array<std::string_view, kSize> & names, std::size_t count)
{
  std::vector<Entry> list(std::min(count, kSize));
  for (std::size_t i = 0; i < list.size(); ++i) {
    list[i].name = names[i];
  }
  return list;
}

/**
 * @brief Takes three of the values of an item.
 * @param item The item.
 * @param first The place of the first one.
 * @return The three values.
 */
Vector3 vectorAt(const Item & item, std::size_t first)
{
  return {item.values[first], item.values[first + 1], item.values[first + 2]};
}

/**
 * @brief Takes an orientation out of the values of an item.
 * @param item The item.
 * @param first The place of its w.
 * @return The orientation.
 */
Quaternion quaternionAt(const Item & item, std::size_t first)
{
  return {
    item.values[first], item.values[first + 1], item.values[first + 2], item.values[first + 3]};
}

/**
 * @brief Checks if a segment belongs to an arm, below the shoulder.
 * @param name The name of the segment.
 * @return True for upper arms, forearms, hands and fingers.
 */
bool isArm(std::string_view name)
{
  const auto has = [name](std::string_view part) {
    return name.find(part) != std::string_view::npos;
  };
  return has("_upper_arm") || has("_forearm") || has("_hand") || has("_carpus") ||
         has("_metacarpal") || has("_phalange");
}

/**
 * @brief Turns the axes of an arm from arms out to arms down: 90 degrees about x, to the other side
 * for each arm. All other segments stay as they are.
 * @param name The name of the segment.
 * @param orientation Orientation from MVN.
 * @return Orientation in the axes of the body.
 */
Quaternion armDown(std::string_view name, const Quaternion & orientation)
{
  if (!isArm(name)) {
    return orientation;
  }
  const double s = name.front() == 'r' ? -M_SQRT1_2 : M_SQRT1_2;
  const auto & [w, x, y, z] = orientation;
  return {
    w * M_SQRT1_2 - x * s, x * M_SQRT1_2 + w * s, y * M_SQRT1_2 + z * s, z * M_SQRT1_2 - y * s};
}

/**
 * @brief The angles of a wrist, whose axes in MVN are turned by 90 degrees about the forearm.
 *
 * MVN: W = Ry(-z) Rx(-+x) Rz(+-y), with the upper sign for the right side. The body has
 * R = Z W Z^-1, where Z turns by 90 degrees about z, to the left on the right side, and
 * R = Ry(-sagittal) Rx(-+frontal) Rz(+-transverse). A quarter turn about z takes x to y and y to
 * -x, so only four entries of W are needed.
 * @param joint The wrist: it has the angles of MVN, and gets those of the body.
 */
void turnWrist(Joint & joint)
{
  const double side = joint.name.front() == 'r' ? 1.0 : -1.0;
  const double a = -joint.sagittal;         /* about y */
  const double b = -side * joint.frontal;   /* about x */
  const double c = side * joint.transverse; /* about z */

  /* Entries of W by row and column. */
  const double w00 = std::cos(a) * std::cos(c) + std::sin(a) * std::sin(b) * std::sin(c);
  const double w01 = -std::cos(a) * std::sin(c) + std::sin(a) * std::sin(b) * std::cos(c);
  const double w02 = std::sin(a) * std::cos(b);
  const double w12 = -std::sin(b);
  const double w22 = std::cos(a) * std::cos(b);

  /* R02 = -side * W12, R12 = side * W02, R22 = W22, R10 = -W01, R11 = W00. */
  joint.sagittal = -std::atan2(-side * w12, w22);
  joint.frontal = side * std::asin(std::clamp(side * w02, -1.0, 1.0));
  joint.transverse = side * std::atan2(-w01, w00);
}

/**
 * @brief Puts three angles of MVN into the planes of the body. Zero and signs stay.
 * @param item Has the angles about x (frontal), y (transverse) and z (sagittal) [deg].
 * @param joint Gets them [rad].
 */
void setAngles(const Item & item, Joint & joint)
{
  joint.frontal = item.values[0] * M_PI / 180.0;
  joint.transverse = item.values[1] * M_PI / 180.0;
  joint.sagittal = item.values[2] * M_PI / 180.0;
}

/**
 * @brief Changes the angles of a joint from the zero and the signs of MVN to those of the body.
 * @param joint The joint.
 */
void toBody(Joint & joint)
{
  const std::string_view part = joint.name.substr(joint.name.find('_') + 1);
  if (part == "toe") {
    joint.sagittal = -joint.sagittal; /* MVN counts toes down */
  } else if (part == "elbow") {       /* another zero of the forearm; back to -180 to 180 degrees */
    joint.transverse = std::remainder(joint.transverse - M_PI / 2.0, 2.0 * M_PI);
  } else if (part == "wrist") {
    turnWrist(joint);
  }
}

/**
 * @brief Finds where the angles of an item belong. A joint connects two points; an angle that
 * belongs to no joint has the point 0 of its two segments.
 * @param angles Has the joints.
 * @param item The item.
 * @return The entry, or nothing when it has no name.
 */
Joint * find(JointAngles & angles, const Item & item)
{
  const std::uint32_t parent = item.id / kPointsPerSegment;
  const std::uint32_t child = item.child / kPointsPerSegment;
  const bool is_joint = item.id % kPointsPerSegment != 0 && item.child % kPointsPerSegment != 0;
  if (is_joint) {
    const bool is_known = child >= 2 && child <= kSegments && kParentSegments[child - 1] == parent;
    return is_known ? &angles.joints[child - 2] : nullptr;
  }
  for (std::size_t i = 0; i < kErgonomic.size(); ++i) {
    const bool is_free = angles.ergonomic.empty() || std::isnan(angles.ergonomic[i].sagittal);
    if (is_free && kErgonomic[i].second == std::pair(parent, child)) {
      angles.ergonomic.resize(kErgonomic.size());
      return &angles.ergonomic[i];
    }
  }
  return nullptr;
}

}  // namespace

/* -- Segments, props, fingers ------------------------------------------------------------------ */

Segments Body::segments(const Datagrams & datagrams)
{
  for (const Datagram & datagram : datagrams) {
    if (static_cast<DatagramType>(datagram.type) == DatagramType::POSE) {
      learn(datagram);
    }
  }
  const bool are_known = !ids_.empty() && ids_.size() == props_ + fingers_;
  Segments result;
  result.body = named<Segment>(kSegmentNames, kSegments);
  result.props = named<Segment>(kPropNames, are_known ? props_ : 0);
  result.fingers =
    named<Segment>(kFingerNames, are_known && fingers_ == kFingerSegments ? fingers_ : 0);

  for (const Datagram & datagram : datagrams) {
    for (const Item & item : datagram.items) {
      Segment * const segment = find(result, item.id);
      if (segment == nullptr) {
        continue;
      }
      switch (static_cast<DatagramType>(datagram.type)) {
        case DatagramType::POSE:
          segment->position = vectorAt(item, 0);
          segment->orientation = armDown(segment->name, quaternionAt(item, 3));
          break;
        case DatagramType::LINEAR:
          segment->position = vectorAt(item, 0);
          segment->velocity = vectorAt(item, 3);
          segment->acceleration = vectorAt(item, 6);
          break;
        case DatagramType::ANGULAR:
          segment->orientation = armDown(segment->name, quaternionAt(item, 0));
          segment->angular_velocity = vectorAt(item, 4);
          segment->angular_acceleration = vectorAt(item, 7);
          break;
        default:
          break;
      }
    }
  }
  return result;
}

void Body::learn(const Datagram & pose)
{
  if (pose.body != body_ || pose.props != props_ || pose.fingers != fingers_) {
    body_ = pose.body;
    props_ = pose.props;
    fingers_ = pose.fingers;
    ids_.clear();
  }
  for (const Item & item : pose.items) {
    if (item.id > body_) {
      ids_.insert(item.id);
    }
  }
}

Segment * Body::find(Segments & segments, std::uint32_t id) const
{
  if (id >= 1 && id <= kSegments) {
    return &segments.body[id - 1];
  }
  const auto found = ids_.find(id);
  if (found == ids_.end()) {
    return nullptr;
  }
  const auto place = static_cast<std::size_t>(std::distance(ids_.begin(), found));
  if (place < segments.props.size()) {
    return &segments.props[place];
  }
  const std::size_t finger = place - std::min(place, props_);
  return place >= props_ && finger < segments.fingers.size() ? &segments.fingers[finger] : nullptr;
}

/* -- Everything else --------------------------------------------------------------------------- */

JointAngles Body::jointAngles(const Datagrams & datagrams)
{
  JointAngles result;
  result.joints = named<Joint>(kJointNames, kJoints);
  for (const Datagram & datagram : datagrams) {
    for (const Item & item : datagram.items) {
      if (Joint * const joint = xsens_mvn_client::find(result, item); joint != nullptr) {
        setAngles(item, *joint);
      }
    }
  }
  std::for_each(result.joints.begin(), result.joints.end(), toBody);
  for (std::size_t i = 0; i < result.ergonomic.size(); ++i) {
    result.ergonomic[i].name = kErgonomic[i].first;
  }
  return result;
}

CenterOfMass Body::centerOfMass(const Datagrams & datagrams)
{
  CenterOfMass result;
  for (const Datagram & datagram : datagrams) {
    for (const Item & item : datagram.items) {
      result.position = vectorAt(item, 0);
      result.velocity = vectorAt(item, 3);
      result.acceleration = vectorAt(item, 6);
    }
  }
  return result;
}

Sensors Body::sensors(const Datagrams & datagrams, double magnetic_unit)
{
  const double unit = magnetic_unit > 0.0 ? magnetic_unit : kNaN;
  Sensors result;
  for (const Datagram & datagram : datagrams) {
    for (const Item & item : datagram.items) {
      if (item.id < 1 || item.id > kSegments) {
        continue;
      }
      Sensor & sensor = result.sensors.emplace_back();
      sensor.segment = kSegmentNames[item.id - 1];
      sensor.orientation = quaternionAt(item, 0);
      sensor.free_acceleration = vectorAt(item, 4);
      sensor.acceleration = vectorAt(item, 7);
      sensor.angular_velocity = vectorAt(item, 10);
      /* A played recording can have zeros for both. Gravity is never zero: they are missing. */
      if (sensor.acceleration == Vector3{}) {
        sensor.acceleration = {kNaN, kNaN, kNaN};
        sensor.angular_velocity = {kNaN, kNaN, kNaN};
      }
      const Vector3 field = vectorAt(item, 13);
      sensor.magnetic_field = {field[0] * unit, field[1] * unit, field[2] * unit};
    }
  }
  return result;
}

Points Body::points(const Datagrams & datagrams)
{
  std::uint32_t lowest = kPointsPerSegment;
  for (const Datagram & datagram : datagrams) {
    for (const Item & item : datagram.items) {
      lowest = std::min(lowest, item.id);
    }
  }
  const std::uint32_t each = lowest < kPointsPerSegment ? kPointsInManual : kPointsPerSegment;
  Points result;
  for (const Datagram & datagram : datagrams) {
    for (const Item & item : datagram.items) {
      const std::uint32_t segment = item.id / each;
      if (segment < 1 || segment > kSegments) {
        continue;
      }
      Point & point = result.points.emplace_back();
      point.segment = kSegmentNames[segment - 1];
      point.number = static_cast<int>(item.id % each);
      /* Only this type has x to the left, y up, z to the front, and centimeters. */
      point.position = {
        item.values[2] * kCentimeter, item.values[0] * kCentimeter, item.values[1] * kCentimeter};
    }
  }
  return result;
}

TimeOfDay Body::timeOfDay(const Datagrams & datagrams)
{
  TimeOfDay result;
  for (const Datagram & datagram : datagrams) {
    for (const Item & item : datagram.items) {
      result.since_midnight = std::chrono::milliseconds(std::llround(item.values[0]));
    }
  }
  return result;
}

}  // namespace xsens_mvn_client
