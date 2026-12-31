/**
 * @file feature_test.cpp
 * @brief Tests each feature with MVN. A recording that MVN plays in a loop is enough for most.
 *
 *   feature_test                                  on the usual port
 *   feature_test --port 9764                      on another one
 *   feature_test --remote 192.168.1.255           where the Remote Control of MVN is asked
 *   feature_test --gtest_filter=-Interactive*     without the tests that ask you to do something
 *
 * What MVN does not stream is left out, and the test says so.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "xsens_mvn_client/client.hpp"

namespace xsens_mvn_client::test
{
namespace
{

using namespace std::chrono_literals;

constexpr double kTurns = 1.0;          /**< from here on a sensor is turned by hand [rad/s] */
constexpr double kFitsSegments = 0.02;  /**< an angle is the one between its segments [rad] */
constexpr double kEnoughData = 0.95;    /**< part of the data that must arrive */
constexpr std::size_t kSegments = 23;   /**< of the body */
constexpr std::size_t kNumJoints = 22;  /**< with three angles each */
constexpr std::size_t kNumFingers = 40; /**< segments of both hands */

Settings the_settings; /**< where MVN sends to, from the command line */

/* -- Calculations ------------------------------------------------------------------------------ */

/**
 * @brief Gives the length of a vector.
 * @param v The vector.
 * @return Its length.
 */
double lengthOf(const Vector3 & v)
{
  return std::hypot(v[0], v[1], v[2]);
}

/**
 * @brief Gives the distance between two points.
 * @param a The one.
 * @param b The other.
 * @return The distance [m].
 */
double distance(const Vector3 & a, const Vector3 & b)
{
  return std::hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/**
 * @brief Finds the turn from one orientation to another.
 * @param a The first one.
 * @param b The second one.
 * @return The turn, seen from the first.
 */
Quaternion turnBetween(const Quaternion & a, const Quaternion & b)
{
  return {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3],
    a[0] * b[1] - a[1] * b[0] - a[2] * b[3] + a[3] * b[2],
    a[0] * b[2] + a[1] * b[3] - a[2] * b[0] - a[3] * b[1],
    a[0] * b[3] - a[1] * b[2] + a[2] * b[1] - a[3] * b[0]};
}

/**
 * @brief Finds one part of the body by its name.
 * @param all The segments or the joints.
 * @param name Its name.
 * @return The part. It must be there.
 */
template <typename Part>
const Part & find(const std::vector<Part> & all, std::string_view name)
{
  const auto found =
    std::find_if(all.begin(), all.end(), [name](const Part & part) { return part.name == name; });
  if (found == all.end()) {
    throw std::out_of_range(std::string(name) + " is missing");
  }
  return *found;
}

/**
 * @brief Calculates how far a segment is turned to the back, about the axis to the left.
 * @param segments All segments.
 * @param before The segment that is nearer to the pelvis.
 * @param after The next one.
 * @return The angle: that of a knee that bends is positive [rad].
 */
double turnToTheBack(const Segments & segments, std::string_view before, std::string_view after)
{
  const Quaternion q =
    turnBetween(find(segments.body, before).orientation, find(segments.body, after).orientation);
  return std::atan2(2 * (q[1] * q[3] + q[0] * q[2]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
}

/**
 * @brief Finds the data of the same moment.
 * @param all The data of another kind, in order.
 * @param moment The moment.
 * @return The data, or nullptr when it is not there.
 */
template <typename Data>
const Data * sameMoment(const std::vector<Data> & all, const Moment & moment)
{
  const auto found = std::find_if(
    all.begin(), all.end(), [&moment](const Data & data) { return data.time == moment.time; });
  return found == all.end() ? nullptr : &*found;
}

/* -- The connection of all tests --------------------------------------------------------------- */

/** @brief What the client called back during FeatureTest::record(). */
struct Recording
{
  std::vector<Segments> segments;    /**< of onSegments() */
  std::vector<JointAngles> angles;   /**< of onJointAngles() */
  std::vector<CenterOfMass> centers; /**< of onCenterOfMass() */
  std::vector<Sensors> sensors;      /**< of onSensors() */
  std::vector<Points> points;        /**< of onPoints() */
  std::vector<TimeOfDay> times;      /**< of onTimeOfDay() */
};

/** @brief One connection to MVN, for all tests of a group. */
class FeatureTest : public testing::Test
{
protected:
  /** @brief Connects, with a callback for each kind of data. */
  static void SetUpTestSuite()
  {
    client_ = std::make_unique<Client>();
    client_->onSegments([](const Segments & data) { recording_.segments.push_back(data); });
    client_->onJointAngles([](const JointAngles & data) { recording_.angles.push_back(data); });
    client_->onCenterOfMass([](const CenterOfMass & data) { recording_.centers.push_back(data); });
    client_->onSensors([](const Sensors & data) { recording_.sensors.push_back(data); });
    client_->onPoints([](const Points & data) { recording_.points.push_back(data); });
    client_->onTimeOfDay([](const TimeOfDay & data) { recording_.times.push_back(data); });
    client_->onError([](const Error & error) {
      std::cout << "  error: " << error.message << "\n";
      last_error_ = error.code;
    });
    connect();
  }

  /** @brief Disconnects. */
  static void TearDownTestSuite() { client_.reset(); }

  /** @brief Connects, also when some kinds of data do not come. */
  static void connect()
  {
    Settings settings = the_settings;
    settings.critical = {"none"};
    const Error error = client_->connect(settings);
    ASSERT_FALSE(error) << error.message;
    std::this_thread::sleep_for(500ms);
  }

  /**
   * @brief Turns the data on for some time. Nobody writes the recording when it is off.
   * @param duration How long.
   * @return All that came.
   */
  static Recording record(std::chrono::milliseconds duration)
  {
    recording_ = {};
    const Error error = client_->startStreaming();
    EXPECT_FALSE(error) << error.message;
    std::this_thread::sleep_for(duration);
    EXPECT_FALSE(client_->stopStreaming());
    return std::exchange(recording_, {});
  }

  /**
   * @brief Expects that the time of the data goes forward.
   * @param all The data of one kind.
   * @param name The kind, for the message of the test.
   */
  template <typename Data>
  static void expectInOrder(const std::vector<Data> & all, const std::string & name)
  {
    for (std::size_t i = 1; i < all.size(); ++i) {
      ASSERT_GT(all[i].time, all[i - 1].time) << name;
      ASSERT_LT(all[i].time - all[i - 1].time, 500ms) << name;
    }
    std::cout << "  " << name << ": " << all.size() << "\n";
  }

  static inline std::unique_ptr<Client> client_;                     /**< the connection */
  static inline Recording recording_;                                /**< see record() */
  static inline std::atomic<ErrorCode> last_error_{ErrorCode::NONE}; /**< of onError() */
};

/* -- The stream -------------------------------------------------------------------------------- */

TEST_F(FeatureTest, IsConnected)
{
  EXPECT_TRUE(client_->isConnected());
  EXPECT_FALSE(client_->info().sender.empty());
  EXPECT_FALSE(client_->info().characters.empty());
  EXPECT_EQ(client_->connect(the_settings).code, ErrorCode::ALREADY_CONNECTED);
}

TEST_F(FeatureTest, EachKindComesInOrder)
{
  const Recording recording = record(3s);
  expectInOrder(recording.segments, "segments");
  expectInOrder(recording.angles, "joint angles");
  expectInOrder(recording.centers, "center of mass");
  expectInOrder(recording.sensors, "sensors");
  expectInOrder(recording.points, "points");
  expectInOrder(recording.times, "time of day");
  EXPECT_FALSE(recording.segments.empty() && recording.angles.empty());
}

TEST_F(FeatureTest, AllKindsOfAMomentHaveTheSameTime)
{
  const Recording recording = record(1s);
  std::size_t count = 0;
  std::size_t with_center = 0;
  for (const Segments & segments : recording.segments) {
    const JointAngles * const angles = sameMoment(recording.angles, segments);
    const CenterOfMass * const center = sameMoment(recording.centers, segments);
    count += angles != nullptr ? 1U : 0U;
    with_center += center != nullptr ? 1U : 0U;
  }
  const double most = kEnoughData * static_cast<double>(recording.segments.size());
  if (recording.segments.empty() || (recording.angles.empty() && recording.centers.empty())) {
    GTEST_SKIP() << "MVN streams only one of them.";
  }
  EXPECT_TRUE(recording.angles.empty() || static_cast<double>(count) > most);
  EXPECT_TRUE(recording.centers.empty() || static_cast<double>(with_center) > most);
}

TEST_F(FeatureTest, NothingComesWhileTheDataIsOff)
{
  static_cast<void>(record(100ms));
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(recording_.segments.empty());
  EXPECT_TRUE(recording_.angles.empty());
  Segments before;
  Segments after;
  if (!client_->getLatest(before)) {
    GTEST_SKIP() << "MVN does not stream the segments.";
  }
  std::this_thread::sleep_for(300ms);
  ASSERT_TRUE(client_->getLatest(after));
  EXPECT_GT(after.time, before.time) << "the client must go on listening";
}

TEST_F(FeatureTest, TheReportKnowsEachKind)
{
  std::this_thread::sleep_for(3s);
  const Report report = client_->report();
  EXPECT_EQ(report.unreadable, 0U) << "this version of MVN has another kind of datagram";
  EXPECT_EQ(report.callback_errors, 0U);
  ASSERT_EQ(report.streams.size(), kKinds);
  for (const StreamReport & stream : report.streams) {
    std::cout << "  " << stream.name << ": " << stream.rate << " Hz\n";
    if (stream.is_here) {
      EXPECT_GT(stream.rate, 5.0) << stream.name;
      EXPECT_GT(stream.arrived, kEnoughData) << stream.name;
    }
  }
}

/* -- The body ---------------------------------------------------------------------------------- */

TEST_F(FeatureTest, EverySegmentHasItsValues)
{
  const Recording recording = record(1s);
  if (recording.segments.empty()) {
    GTEST_SKIP() << "MVN does not stream the segments.";
  }
  const Segments & segments = recording.segments.back();
  ASSERT_EQ(segments.body.size(), kSegments);
  for (const Segment & segment : segments.body) {
    const Quaternion & q = segment.orientation;
    EXPECT_NEAR(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3], 1.0, 0.01) << segment.name;
    EXPECT_LT(distance(segment.position, find(segments.body, "pelvis").position), 1.6)
      << segment.name << ": the length is not in m";
    EXPECT_LT(lengthOf(segment.velocity), 20.0) << segment.name;
    EXPECT_LT(lengthOf(segment.angular_velocity), 40.0) << segment.name;
  }
}

TEST_F(FeatureTest, TheCenterOfMassIsNearThePelvis)
{
  const Recording recording = record(1s);
  if (recording.centers.empty() || recording.segments.empty()) {
    GTEST_SKIP() << "MVN does not stream the center of mass, or not the segments.";
  }
  const Segments * const segments = sameMoment(recording.segments, recording.centers.front());
  ASSERT_NE(segments, nullptr);
  EXPECT_LT(
    distance(recording.centers.front().position, find(segments->body, "pelvis").position), 0.6);
}

TEST_F(FeatureTest, TheJointAnglesFitTheSegments)
{
  struct Pair
  {
    std::string_view joint;  /**< its angle in the sagittal plane */
    std::string_view before; /**< the segment before it */
    std::string_view after;  /**< the segment after it */
    double sign;             /**< -1 where it bends to the front */
  };
  const std::vector<Pair> pairs{
    {"right_hip", "pelvis", "right_upper_leg", -1.0},
    {"left_hip", "pelvis", "left_upper_leg", -1.0},
    {"right_knee", "right_upper_leg", "right_lower_leg", 1.0},
    {"left_knee", "left_upper_leg", "left_lower_leg", 1.0},
    {"right_ankle", "right_lower_leg", "right_foot", -1.0},
    {"left_ankle", "left_lower_leg", "left_foot", -1.0},
    {"right_elbow", "right_upper_arm", "right_forearm", -1.0},
    {"left_elbow", "left_upper_arm", "left_forearm", -1.0}};
  const Recording recording = record(5s);
  if (recording.angles.empty() || recording.segments.empty()) {
    GTEST_SKIP() << "MVN does not stream the joint angles, or not the segments.";
  }
  ASSERT_EQ(recording.angles.front().joints.size(), kNumJoints);
  std::size_t count = 0;
  std::map<std::string_view, double> wrong;
  for (const JointAngles & angles : recording.angles) {
    if (const Segments * const segments = sameMoment(recording.segments, angles)) {
      ++count;
      for (const Pair & pair : pairs) {
        const double expected = pair.sign * turnToTheBack(*segments, pair.before, pair.after);
        const double error =
          std::remainder(find(angles.joints, pair.joint).sagittal - expected, 2 * M_PI);
        wrong[pair.joint] = std::max(wrong[pair.joint], std::abs(error));
      }
    }
  }
  ASSERT_GT(count, 0U);
  for (const auto & [joint, error] : wrong) {
    EXPECT_LT(error, kFitsSegments) << joint << ": this version of MVN has other axes or signs";
  }
}

TEST_F(FeatureTest, TheErgonomicAnglesFitTheSegments)
{
  const Recording recording = record(3s);
  std::size_t count = 0;
  for (const JointAngles & angles : recording.angles) {
    const Segments * const segments = sameMoment(recording.segments, angles);
    if (segments != nullptr && !angles.ergonomic.empty()) {
      ++count;
      ASSERT_NEAR(
        find(angles.ergonomic, "pelvis_t8").sagittal, turnToTheBack(*segments, "pelvis", "t8"),
        3 * kFitsSegments);
    }
  }
  if (count == 0) {
    GTEST_SKIP() << "MVN does not stream the ergonomic angles, or not the segments.";
  }
}

TEST_F(FeatureTest, TheFingersAreAtTheirHand)
{
  const Recording recording = record(1s);
  if (recording.segments.empty() || recording.segments.back().fingers.empty()) {
    GTEST_SKIP() << "MVN does not stream the fingers.";
  }
  const Segments & segments = recording.segments.back();
  ASSERT_EQ(segments.fingers.size(), kNumFingers);
  for (const Segment & finger : segments.fingers) {
    const bool is_left = finger.name.substr(0, 4) == "left";
    const Segment & hand = find(segments.body, is_left ? "left_hand" : "right_hand");
    EXPECT_LT(distance(finger.position, hand.position), 0.3) << finger.name;
  }
  std::cout << "  props: " << segments.props.size() << "\n";
}

TEST_F(FeatureTest, ThePointsLieOnTheirSegments)
{
  const Recording recording = record(1s);
  if (recording.points.empty() || recording.segments.empty()) {
    GTEST_SKIP() << "MVN does not stream the Virtual Optical Marker Set, or not the segments.";
  }
  const Points & points = recording.points.front();
  const Segments * const segments = sameMoment(recording.segments, points);
  ASSERT_NE(segments, nullptr);
  EXPECT_GE(points.points.size(), 38U);
  for (const Point & point : points.points) {
    EXPECT_LT(distance(point.position, find(segments->body, point.segment).position), 0.7)
      << point.segment << ", number " << point.number;
  }
}

/* -- The sensors of the suit ------------------------------------------------------------------- */

TEST_F(FeatureTest, TheSensorsMeasureTheirOwnTurn)
{
  const Recording recording = record(8s);
  if (recording.sensors.empty()) {
    GTEST_SKIP() << "MVN does not stream the Motion Tracker Kinematics.";
  }
  /* The angular velocity must be the one with which the orientation changes. */
  std::size_t count = 0;
  std::size_t turning = 0;
  bool has_values = false;
  double both = 0.0;
  double square = 0.0;
  for (std::size_t i = 1; i < recording.sensors.size(); ++i) {
    const Sensors & before = recording.sensors[i - 1];
    const Sensors & now = recording.sensors[i];
    const double time = std::chrono::duration<double>(now.time - before.time).count();
    if (now.sensors.size() != before.sensors.size()) {
      continue;
    }
    for (std::size_t j = 0; j < now.sensors.size(); ++j) {
      ++count;
      has_values = has_values || !std::isnan(now.sensors[j].angular_velocity[0]);
      if (lengthOf(now.sensors[j].angular_velocity) < kTurns) {
        continue;
      }
      ++turning;
      const Quaternion turn =
        turnBetween(before.sensors[j].orientation, now.sensors[j].orientation);
      for (std::size_t axis = 0; axis < 3; ++axis) {
        const double speed = 2 * std::copysign(turn[axis + 1], turn[axis + 1] * turn[0]) / time;
        both += speed *
                (now.sensors[j].angular_velocity[axis] + before.sensors[j].angular_velocity[axis]) /
                2;
        square += speed * speed;
      }
    }
  }
  ASSERT_GT(count, 0U);
  if (!has_values) {
    GTEST_SKIP() << "This MVN sends the sensors without acceleration and angular velocity.";
  }
  if (turning == 0) {
    GTEST_SKIP() << "No sensor turns: take one in the hand, or move with the suit.";
  }
  std::cout << "  angular velocity " << both / square << " of that of the orientation\n";
  EXPECT_NEAR(both / square, 1.0, 0.15) << "57 would be deg/s";
}

/* -- What comes rarely ------------------------------------------------------------------------- */

TEST_F(FeatureTest, TheTimeOfDayIsThatOfMvn)
{
  const Recording recording = record(1s);
  if (recording.times.empty()) {
    GTEST_SKIP() << "MVN does not stream the Time Code.";
  }
  EXPECT_LT(recording.times.back().since_midnight, 24h);
  EXPECT_GT(recording.times.back().since_midnight, 0ms);
}

TEST_F(FeatureTest, TheSizeOfTheBodyIsKnown)
{
  std::this_thread::sleep_for(12s); /* MVN sends it each 10 s */
  const StreamInfo info = client_->info();
  std::cout << "  the name of the person has " << info.person.name.size() << " letters\n";
  if (info.scale.segments.empty()) {
    GTEST_SKIP() << "MVN does not stream the Character Scale.";
  }
  EXPECT_EQ(info.scale.segments.size(), kSegments);
  EXPECT_FALSE(info.scale.points.empty());
  for (const ScaleSegment & segment : info.scale.segments) {
    EXPECT_LT(lengthOf(segment.origin), 3.0) << segment.name;
  }
}

TEST_F(FeatureTest, CanConnectAgain)
{
  EXPECT_FALSE(client_->disconnect());
  EXPECT_FALSE(client_->isConnected());
  ASSERT_NO_FATAL_FAILURE(connect());
  EXPECT_TRUE(client_->isConnected());
}

/* -- With a person ----------------------------------------------------------------------------- */

/** @brief Tests that ask you to do something, with a new connection. */
class InteractiveTest : public FeatureTest
{
protected:
  /**
   * @brief Asks the person to do something.
   * @param what What to do.
   * @return False when the person does not want to, or nobody is there.
   */
  static bool ask(const std::string & what)
  {
    std::cout << "\n" << what << " Then press ENTER, or s and ENTER to leave this test out: ";
    std::string answer;
    return std::getline(std::cin, answer) && answer != "s";
  }

  /**
   * @brief Asks the person if something is so.
   * @param question The question.
   * @return True only for a yes.
   */
  static bool isTrue(const std::string & question)
  {
    std::cout << "\n" << question << " y or n, and ENTER: ";
    std::string answer;
    return std::getline(std::cin, answer) && answer == "y";
  }
};

TEST_F(InteractiveTest, APauseIsToldAndEndsByItself)
{
  last_error_ = ErrorCode::NONE;
  if (!ask("Pause MVN.")) {
    GTEST_SKIP();
  }
  std::this_thread::sleep_for(the_settings.lost_timeout + 500ms);
  EXPECT_TRUE(last_error_ == ErrorCode::PAUSED || last_error_ == ErrorCode::SILENT);
  EXPECT_EQ(client_->report().health, Health::ERROR);
  if (!ask("Let MVN go on.")) {
    GTEST_SKIP();
  }
  EXPECT_FALSE(record(1s).angles.empty()) << "no data after the pause";
  EXPECT_NE(client_->report().health, Health::ERROR);
}

TEST_F(InteractiveTest, AMarkerGoesIntoTheRecordingOfMvn)
{
  if (!ask(
        "Switch on the Remote Control in the preferences of MVN. Open a live session, and do not "
        "record.")) {
    GTEST_SKIP();
  }
  EXPECT_EQ(client_->addMarker("too early").code, ErrorCode::NOT_RECORDING);
  Error error = client_->startRecording("xsens_mvn_client_feature_test");
  ASSERT_FALSE(error) << error.message;
  std::this_thread::sleep_for(2s);
  error = client_->addMarker("feature_test");
  EXPECT_FALSE(error) << error.message;
  std::this_thread::sleep_for(1s);
  error = client_->stopRecording();
  EXPECT_FALSE(error) << error.message;
  EXPECT_TRUE(isTrue(
    "Open the recording xsens_mvn_client_feature_test in MVN. Does it have the marker feature_test "
    "about 2 s after its start?"));
}

TEST_F(InteractiveTest, ANetworkThatIsGoneIsNoticed)
{
  last_error_ = ErrorCode::NONE;
  if (!ask("Pull the network cable out of the computer with MVN.")) {
    GTEST_SKIP();
  }
  std::this_thread::sleep_for(the_settings.lost_timeout + 500ms);
  EXPECT_EQ(last_error_, ErrorCode::SILENT);
  EXPECT_TRUE(client_->isConnected()) << "it must go on listening";
  if (!ask("Plug it in again, and wait until MVN streams.")) {
    GTEST_SKIP();
  }
  EXPECT_FALSE(record(1s).angles.empty()) << "no data after the cable is back";
}

}  // namespace
}  // namespace xsens_mvn_client::test

/**
 * @brief Reads the command and runs the tests.
 * @param argc Number of words of the command.
 * @param argv The words: options of GoogleTest, and those at the top of this file.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  using namespace xsens_mvn_client;
  testing::InitGoogleTest(&argc, argv); /* takes its own options out */
  const std::vector<std::string> words(argv + 1, argv + argc);
  for (std::size_t i = 0; i < words.size(); i += 2) {
    const bool has_value = i + 1 < words.size();
    if (has_value && words[i] == "--port") {
      test::the_settings.port = std::atoi(words[i + 1].c_str());
    } else if (has_value && words[i] == "--remote") {
      test::the_settings.remote_address = words[i + 1];
    } else {
      std::cerr << words[i] << ": only --port and --remote, with a value.\n";
      return 1;
    }
  }
  return RUN_ALL_TESTS();
}
