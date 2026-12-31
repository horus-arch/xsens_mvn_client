/**
 * @file body_test.cpp
 * @brief Names, axes and signs: from MVN to the body.
 */

#include "sensors/body.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

#include "bytes.hpp"

namespace xsens_mvn_client
{
namespace
{

constexpr double kDegree = M_PI / 180.0; /**< [rad] */
const double kHalf = std::sqrt(0.5);     /**< cosine and sine of 45 degrees */

using Matrix = std::array<std::array<double, 3>, 3>; /**< a rotation, by rows */

/** @brief One rotation after the other. */
Matrix operator*(const Matrix & a, const Matrix & b)
{
  Matrix result{};
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      for (std::size_t k = 0; k < 3; ++k) {
        result[i][j] += a[i][k] * b[k][j];
      }
    }
  }
  return result;
}

/** @brief A turn about x. */
Matrix aboutX(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
}

/** @brief A turn about y. */
Matrix aboutY(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
}

/** @brief A turn about z. */
Matrix aboutZ(double angle)
{
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}

/** @brief Where a vector of a segment points. */
Vector3 turned(const Quaternion & q, const Vector3 & v)
{
  const auto & [w, x, y, z] = q;
  const Vector3 t{2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])};
  return {
    v[0] + w * t[0] + y * t[2] - z * t[1], v[1] + w * t[1] + z * t[0] - x * t[2],
    v[2] + w * t[2] + x * t[1] - y * t[0]};
}

/** @brief Reads what the client would get for these items. */
Datagram make(DatagramType type, const std::vector<ItemBytes> & items, Header header = {})
{
  const int number = static_cast<int>(type);
  header.type = (number < 10 ? "0" : "") + std::to_string(number);
  Datagram result;
  EXPECT_TRUE(read(datagram(header, items), result));
  return result;
}

/** @brief The entry with a name. */
template <typename Entry>
Entry named(const std::vector<Entry> & list, std::string_view name)
{
  const auto found = std::find_if(
    list.begin(), list.end(), [name](const Entry & entry) { return entry.name == name; });
  EXPECT_NE(found, list.end()) << name;
  return found == list.end() ? Entry{} : *found;
}

/* -- Segments ----------------------------------- */

/** @brief The number of a segment in MVN. */
std::uint32_t numberOf(const std::string & name)
{
  const std::vector<Segment> body = Body().segments({}).body;
  for (std::size_t i = 0; i < body.size(); ++i) {
    if (body[i].name == name) {
      return static_cast<std::uint32_t>(i + 1);
    }
  }
  ADD_FAILURE() << name;
  return 0;
}

/** @brief The orientation of a segment when MVN sends this one. */
Quaternion orientationOf(const std::string & name, const Quaternion & q)
{
  const Datagram angular =
    make(DatagramType::ANGULAR, {{{numberOf(name)}, {q[0], q[1], q[2], q[3], 0, 0, 0, 0, 0, 0}}});
  return named(Body().segments({angular}).body, name).orientation;
}

TEST(Segments, HaveTheNumbersOfMvn)
{
  EXPECT_EQ(numberOf("pelvis"), 1U);
  EXPECT_EQ(numberOf("right_hand"), 11U);
  EXPECT_EQ(numberOf("right_foot"), 18U);
  EXPECT_EQ(numberOf("left_toe"), 23U);
  EXPECT_EQ(Body().segments({}).body.size(), 23U);
}

TEST(Segments, PutThePoseAndTheMotionTogether)
{
  Body body;
  const Datagram linear = make(
    DatagramType::LINEAR,
    {{{16}, {1, 2, 3, 4, 5, 6, 7, 8, 9}}, {{0}, {9, 9, 9, 9, 9, 9, 9, 9, 9}}});
  const Datagram angular =
    make(DatagramType::ANGULAR, {{{16}, {0.5, 0.5, -0.5, 0.5, 1, 2, 3, 4, 5, 6}}});
  const Segments segments = body.segments({angular, linear});
  const Segment leg = named(segments.body, "right_upper_leg");
  EXPECT_EQ(leg.position, (Vector3{1, 2, 3}));
  EXPECT_EQ(leg.velocity, (Vector3{4, 5, 6}));
  EXPECT_EQ(leg.acceleration, (Vector3{7, 8, 9}));
  EXPECT_EQ(leg.orientation, (Quaternion{0.5, 0.5, -0.5, 0.5}));
  EXPECT_EQ(leg.angular_velocity, (Vector3{1, 2, 3}));
  EXPECT_EQ(leg.angular_acceleration, (Vector3{4, 5, 6}));
  EXPECT_TRUE(std::isnan(named(segments.body, "pelvis").position[0])) << "it was not sent";
  EXPECT_TRUE(segments.props.empty());
  EXPECT_TRUE(segments.fingers.empty());

  const Datagram pose = make(DatagramType::POSE, {{{16}, {1, 2, 3, 1, 0, 0, 0}}});
  const Segment only_pose = named(body.segments({pose}).body, "right_upper_leg");
  EXPECT_EQ(only_pose.orientation[0], 1.0);
  EXPECT_TRUE(std::isnan(only_pose.velocity[0]));
}

TEST(Segments, WithTheArmsOutAnArmPointsToTheSide)
{
  /* MVN gives no turn at all for every segment of a person with the arms out. In the axes of the
   * body z goes along the arm to the shoulder: to the left for the right arm. */
  const Quaternion none{1, 0, 0, 0};
  for (const std::string part : {"_upper_arm", "_forearm", "_hand"}) {
    const Quaternion right = orientationOf("right" + part, none);
    const Quaternion left = orientationOf("left" + part, none);
    EXPECT_NEAR(turned(right, {0, 0, 1})[1], 1.0, 1e-6);
    EXPECT_NEAR(turned(left, {0, 0, 1})[1], -1.0, 1e-6);
    EXPECT_NEAR(turned(left, {1, 0, 0})[0], 1.0, 1e-6);
  }
}

TEST(Segments, WithTheArmsDownAllAreTheSame)
{
  /* The right arm comes down by a turn of 90 degrees about x to the front, the left one by -90. */
  for (const Quaternion & arm :
       {orientationOf("right_forearm", {kHalf, kHalf, 0, 0}),
        orientationOf("left_forearm", {kHalf, -kHalf, 0, 0})}) {
    EXPECT_NEAR(std::abs(arm[0]), 1.0, 1e-6);
    EXPECT_NEAR(arm[1], 0.0, 1e-6);
  }
  const Quaternion any{0.5, 0.5, -0.5, 0.5};
  EXPECT_EQ(orientationOf("right_shoulder", any), any);
  EXPECT_EQ(orientationOf("left_foot", any), any);
}

/** @brief A person with props and fingers: x is the place in the datagram, from 0. */
Datagram wholePose(std::uint8_t props, std::uint8_t fingers, std::uint8_t body = 23)
{
  Header header;
  header.body = body;
  header.props = props;
  header.fingers = fingers;
  std::vector<ItemBytes> items;
  for (std::uint32_t i = 0; i < std::uint32_t{body} + props + fingers; ++i) {
    items.push_back({{i + 1}, {double(i), 0, 0, 1, 0, 0, 0}});
  }
  return make(DatagramType::POSE, items, header);
}

TEST(Segments, PropsAndFingersHaveTheirPlaces)
{
  /* The motion comes first, and its header does not say how many there are. */
  const Datagram linear = make(
    DatagramType::LINEAR,
    {{{25}, {24, 0, 0, 1, 2, 3, 4, 5, 6}}, {{26}, {25, 0, 0, 7, 8, 9, 4, 5, 6}}});
  const Segments segments = Body().segments({linear, wholePose(2, 40)});
  ASSERT_EQ(segments.props.size(), 2U);
  EXPECT_EQ(segments.props[0].name, "prop_1");
  EXPECT_EQ(segments.props[0].position[0], 23.0);
  EXPECT_EQ(segments.props[1].position[0], 24.0);
  EXPECT_EQ(segments.props[1].velocity, (Vector3{1, 2, 3}));
  ASSERT_EQ(segments.fingers.size(), 40U);
  EXPECT_EQ(segments.fingers[0].name, "left_carpus");
  EXPECT_EQ(segments.fingers[0].position[0], 25.0);
  EXPECT_EQ(segments.fingers[0].velocity, (Vector3{7, 8, 9}));
  EXPECT_EQ(segments.fingers[39].position[0], 64.0);
  EXPECT_EQ(segments.fingers[20].name, "right_carpus");
  EXPECT_GT(segments.fingers[19].orientation[1], 0.7) << "turned as the left hand";
  EXPECT_LT(segments.fingers[20].orientation[1], -0.7) << "turned as the right hand";
}

TEST(Segments, APropThatIsAddedMovesTheNumbersOfTheFingers)
{
  Body body;
  EXPECT_EQ(body.segments({wholePose(0, 40)}).fingers[0].position[0], 23.0);
  const Segments segments = body.segments({wholePose(1, 40)});
  ASSERT_EQ(segments.props.size(), 1U);
  EXPECT_EQ(segments.props[0].position[0], 23.0);
  EXPECT_EQ(segments.fingers[0].position[0], 24.0);
  EXPECT_EQ(segments.body[22].position[0], 22.0);
}

TEST(Segments, ASecondFootIsNoFinger)
{
  /* A recording of MVN 2026 has a segment 24, RightFootGeneric. */
  const Segments segments = Body().segments({wholePose(0, 0, 24)});
  EXPECT_TRUE(segments.fingers.empty());
  EXPECT_TRUE(segments.props.empty());
  EXPECT_EQ(segments.body.size(), 23U);
}

/* -- Joint angles ------------------------------- */

/** @brief The two points of each joint as MVN sends them, some of them. */
const std::vector<std::pair<std::string, std::vector<std::uint32_t>>> kSomeJoints{
  {"l5_s1", {point(1, 2), point(2, 1)}},          {"c1_head", {point(6, 2), point(7, 1)}},
  {"right_clavicle", {point(5, 3), point(8, 1)}}, {"left_shoulder", {point(12, 2), point(13, 1)}},
  {"right_elbow", {point(9, 2), point(10, 1)}},   {"left_elbow", {point(13, 2), point(14, 1)}},
  {"right_wrist", {point(10, 2), point(11, 1)}},  {"left_wrist", {point(14, 2), point(15, 1)}},
  {"right_hip", {point(1, 3), point(16, 1)}},     {"right_knee", {point(16, 2), point(17, 1)}},
  {"left_knee", {point(20, 2), point(21, 1)}},    {"right_ankle", {point(17, 2), point(18, 1)}},
  {"right_toe", {point(18, 2), point(19, 1)}},    {"left_toe", {point(22, 2), point(23, 1)}}};

/** @brief The angles of a joint when MVN sends these, about x, y and z [deg]. */
Joint jointOf(const std::string & name, const std::vector<double> & mvn)
{
  for (const auto & [joint, points] : kSomeJoints) {
    if (joint == name) {
      return named(
        Body::jointAngles({make(DatagramType::JOINT_ANGLES, {{points, mvn}})}).joints, name);
    }
  }
  ADD_FAILURE() << name;
  return {};
}

TEST(JointAngles, AreFoundByTheirTwoSegments)
{
  for (const auto & [name, points] : kSomeJoints) {
    const JointAngles angles =
      Body::jointAngles({make(DatagramType::JOINT_ANGLES, {{points, {0, 0, 5}}})});
    ASSERT_EQ(angles.joints.size(), 22U);
    EXPECT_TRUE(angles.ergonomic.empty());
    for (const Joint & joint : angles.joints) {
      EXPECT_EQ(std::isfinite(joint.transverse), joint.name == name) << joint.name;
    }
  }
}

TEST(JointAngles, WhatHasNoNameIsLeftOut)
{
  /* A foot with an extra segment, two segments that have no joint, and none at all. */
  const JointAngles angles = Body::jointAngles({make(
    DatagramType::JOINT_ANGLES, {{{point(18, 4), point(24, 1)}, {1, 1, 1}},
                                 {{point(2, 1), point(17, 1)}, {1, 1, 1}},
                                 {{point(0, 1), point(1, 1)}, {1, 1, 1}},
                                 {{point(1, 0), point(2, 0)}, {1, 1, 1}}})});
  EXPECT_TRUE(angles.ergonomic.empty());
  for (const Joint & joint : angles.joints) {
    EXPECT_TRUE(std::isnan(joint.sagittal)) << joint.name;
  }
}

TEST(JointAngles, MostJointsOnlyChangeTheOrder)
{
  for (const std::string name :
       {"l5_s1", "c1_head", "right_clavicle", "left_shoulder", "right_hip", "left_knee",
        "right_ankle"}) {
    const Joint joint = jointOf(name, {10, -20, 30});
    EXPECT_NEAR(joint.frontal, 10 * kDegree, 1e-9) << name;
    EXPECT_NEAR(joint.transverse, -20 * kDegree, 1e-9) << name;
    EXPECT_NEAR(joint.sagittal, 30 * kDegree, 1e-9) << name;
  }
}

TEST(JointAngles, ToesUpArePositive)
{
  for (const std::string name : {"right_toe", "left_toe"}) {
    EXPECT_NEAR(jointOf(name, {0, 0, 25}).sagittal, -25 * kDegree, 1e-9);
    EXPECT_NEAR(jointOf(name, {0, 0, -25}).sagittal, 25 * kDegree, 1e-9);
  }
}

TEST(JointAngles, TheForearmHasAnotherZeroAndStaysInRange)
{
  for (const std::string name : {"right_elbow", "left_elbow"}) {
    EXPECT_NEAR(jointOf(name, {0, 90, 0}).transverse, 0.0, 1e-9);
    EXPECT_NEAR(jointOf(name, {0, 120, 0}).transverse, 30 * kDegree, 1e-9);
    /* Below -90 the difference passes -180: the same angle from the other side. */
    EXPECT_NEAR(jointOf(name, {0, -172, 0}).transverse, 98 * kDegree, 1e-9);
  }
}

TEST(JointAngles, AWristThatOnlyBendsStaysInOnePlane)
{
  /* MVN calls bending of the wrist to the palm z, and x to the side of the little finger. With the
   * arms down and the palms inward, the body has the same movements in the frontal and in the
   * sagittal plane. */
  for (const std::string name : {"right_wrist", "left_wrist"}) {
    const Joint bent = jointOf(name, {0, 0, 40});
    EXPECT_NEAR(std::abs(bent.frontal), 40 * kDegree, 1e-9);
    EXPECT_NEAR(bent.sagittal, 0.0, 1e-9);
    EXPECT_NEAR(bent.transverse, 0.0, 1e-9);
    const Joint aside = jointOf(name, {15, 0, 0});
    EXPECT_NEAR(std::abs(aside.sagittal), 15 * kDegree, 1e-9);
    EXPECT_NEAR(aside.frontal, 0.0, 1e-9);
    EXPECT_NEAR(jointOf(name, {0, 20, 0}).transverse, 20 * kDegree, 1e-9);
  }
}

TEST(JointAngles, AWristIsTheSameRotationInOtherAxes)
{
  /* The rotation that the three angles describe, written out with matrices. */
  for (const bool is_right : {true, false}) {
    const double side = is_right ? 1.0 : -1.0;
    const auto rotation = [side](double sagittal, double frontal, double transverse) {
      return aboutY(-sagittal) * aboutX(-side * frontal) * aboutZ(side * transverse);
    };
    for (const std::vector<double> & mvn :
         {std::vector<double>{16.8, 31.2, -24.6}, {-70, 100, 60}, {5, -170, 80}}) {
      const Matrix in_mvn = rotation(mvn[2] * kDegree, mvn[0] * kDegree, mvn[1] * kDegree);
      const Matrix expected = aboutZ(side * 90 * kDegree) * in_mvn * aboutZ(-side * 90 * kDegree);
      const Joint joint = jointOf(is_right ? "right_wrist" : "left_wrist", mvn);
      const Matrix found = rotation(joint.sagittal, joint.frontal, joint.transverse);
      for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
          EXPECT_NEAR(found[i][j], expected[i][j], 1e-6);
        }
      }
    }
  }
}

TEST(JointAngles, AnErgonomicAngleIsNoJointAndAPairThatComesTwiceIsTwo)
{
  /* The order and the pairs are those of MVN 2025. */
  const JointAngles angles = Body::jointAngles({make(
    DatagramType::JOINT_ANGLES, {{{point(1, 2), point(2, 1)}, {99, 99, 99}}, /* a joint */
                                 {{point(5, 0), point(7, 0)}, {1, 2, 3}},
                                 {{point(5, 0), point(13, 0)}, {4, 5, 6}},
                                 {{point(5, 0), point(9, 0)}, {7, 8, 9}},
                                 {{point(1, 0), point(5, 0)}, {10, 11, 12}},
                                 {{point(1, 0), point(1, 0)}, {13, 14, 15}},
                                 {{point(1, 0), point(5, 0)}, {16, 17, 18}}})});
  EXPECT_NEAR(angles.joints[0].sagittal, 99 * kDegree, 1e-9);
  EXPECT_TRUE(std::isnan(angles.joints[1].sagittal));
  const std::vector<std::string> names{"t8_head",   "t8_left_upper_arm", "t8_right_upper_arm",
                                       "pelvis_t8", "vertical_pelvis",   "vertical_t8"};
  ASSERT_EQ(angles.ergonomic.size(), names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    const double first = 3.0 * static_cast<double>(i);
    EXPECT_EQ(angles.ergonomic[i].name, names[i]);
    EXPECT_NEAR(angles.ergonomic[i].frontal, (first + 1) * kDegree, 1e-9) << names[i];
    EXPECT_NEAR(angles.ergonomic[i].transverse, (first + 2) * kDegree, 1e-9) << names[i];
    EXPECT_NEAR(angles.ergonomic[i].sagittal, (first + 3) * kDegree, 1e-9) << names[i];
  }
}

/* -- Everything else ---------------------------- */

TEST(CenterOfMass, ComesWithAndWithoutItsMotion)
{
  const CenterOfMass all =
    Body::centerOfMass({make(DatagramType::CENTER_OF_MASS, {{{}, {1, 2, 3, 4, 5, 6, 7, 8, 9}}})});
  EXPECT_EQ(all.position, (Vector3{1, 2, 3}));
  EXPECT_EQ(all.velocity, (Vector3{4, 5, 6}));
  EXPECT_EQ(all.acceleration, (Vector3{7, 8, 9}));
  const CenterOfMass old =
    Body::centerOfMass({make(DatagramType::CENTER_OF_MASS, {{{}, {1, 2, 3}}})});
  EXPECT_EQ(old.position, (Vector3{1, 2, 3}));
  EXPECT_TRUE(std::isnan(old.velocity[0]));
}

TEST(Points, BothWaysToNumberThemWorkAndCentimetersBecomeMeters)
{
  for (const std::uint32_t each : {100U, 256U}) {
    /* This one type has y up and centimeters: a point on the pelvis and one on the left toe. */
    const Points points = Body::points({make(
      DatagramType::POINTS, {{{1 * each + 3}, {50, 75, 200}}, {{23 * each + 14}, {25, 0, 300}}})});
    ASSERT_EQ(points.points.size(), 2U);
    EXPECT_EQ(points.points[0].segment, "pelvis");
    EXPECT_EQ(points.points[0].number, 3);
    EXPECT_EQ(points.points[0].position, (Vector3{2, 0.5, 0.75}));
    EXPECT_EQ(points.points[1].segment, "left_toe");
    EXPECT_EQ(points.points[1].number, 14);
  }
}

TEST(Sensors, ComeAsMvnMeasuresThem)
{
  const Datagram two = make(
    DatagramType::SENSORS, {{{1}, {0.5, 0.5, 0.5, 0.5, 1, 2, 3, 0, 0, 9.75, 0, 0, 1, 0.5, 0, 0}},
                            {{11}, {1, 0, 0, 0, 0, 0, 0, 0, 9.75, 0, 0, 0, 0, 0, 0.5, 0}}});
  const Sensors with_unit = Body::sensors({two}, 1e-4);
  ASSERT_EQ(with_unit.sensors.size(), 2U);
  const Sensor & pelvis = with_unit.sensors[0];
  EXPECT_EQ(pelvis.segment, "pelvis");
  EXPECT_EQ(with_unit.sensors[1].segment, "right_hand");
  EXPECT_EQ(pelvis.orientation, (Quaternion{0.5, 0.5, 0.5, 0.5}))
    << "of the sensor: no arm is down";
  EXPECT_EQ(pelvis.free_acceleration, (Vector3{1, 2, 3}));
  EXPECT_EQ(pelvis.acceleration, (Vector3{0, 0, 9.75}));
  EXPECT_EQ(pelvis.angular_velocity, (Vector3{0, 0, 1}));
  EXPECT_NEAR(pelvis.magnetic_field[0], 0.5e-4, 1e-12);
  EXPECT_TRUE(std::isnan(Body::sensors({two}, 0.0).sensors[0].magnetic_field[0]))
    << "its unit is not known";
}

TEST(Sensors, ZerosOfARecordingAreMissingValues)
{
  const Datagram recorded =
    make(DatagramType::SENSORS, {{{1}, {1, 0, 0, 0, 1, 2, 3, 0, 0, 0, 0, 0, 0, 0.5, 0, 0}}});
  const Sensor pelvis = Body::sensors({recorded}, 1e-4).sensors.at(0);
  EXPECT_TRUE(std::isnan(pelvis.acceleration[2]));
  EXPECT_TRUE(std::isnan(pelvis.angular_velocity[2]));
  EXPECT_EQ(pelvis.free_acceleration, (Vector3{1, 2, 3})) << "this one is there";
}

TEST(TimeOfDay, IsInMilliseconds)
{
  Header header;
  header.type = "25";
  Datagram result;
  const std::string text = "00:01:02.003";
  ASSERT_TRUE(read(datagram(header, Bytes(text.begin(), text.end())), result));
  EXPECT_EQ(Body::timeOfDay({result}).since_midnight, std::chrono::milliseconds(62'003));
}

}  // namespace
}  // namespace xsens_mvn_client
