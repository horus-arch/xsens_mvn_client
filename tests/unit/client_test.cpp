/**
 * @file client_test.cpp
 * @brief The client from the network to the callbacks. The datagrams come from the test itself.
 */

#include "xsens_mvn_client/client.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "bytes.hpp"
#include "connection/udp_port.hpp"
#include <asio/buffer.hpp>
#include <asio/io_context.hpp>
#include <asio/ip/address.hpp>
#include <asio/ip/udp.hpp>

namespace xsens_mvn_client
{
namespace
{

using std::chrono::milliseconds;

constexpr milliseconds kMargin{500}; /**< a loaded computer, and the way back */

/** @brief Settings with ports of this process, on this computer only. */
Settings onOwnPorts()
{
  Settings settings;
  settings.address = "127.0.0.1";
  settings.port = 20000 + 2 * (getpid() % 5000);
  settings.remote_port = settings.port + 1;
  settings.connect_timeout = milliseconds(3000);
  settings.lost_timeout = milliseconds(200);
  return settings;
}

/** @brief Runs something and gives its time. */
template <typename Function>
Clock::duration timeOf(Function function)
{
  const Clock::time_point start = Clock::now();
  function();
  return Clock::now() - start;
}

/* -- Without MVN -------------------------------- */

TEST(WithoutMvn, NothingWaitsWithoutAConnection)
{
  Client client;
  Segments segments;
  Attributes answer;
  EXPECT_FALSE(client.isConnected());
  EXPECT_FALSE(client.getLatest(segments));
  EXPECT_EQ(client.startStreaming().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.stopStreaming().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.addMarker().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.startRecording().code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.ask("Identify", {}, answer).code, ErrorCode::NOT_CONNECTED);
  EXPECT_EQ(client.report().health, Health::ERROR);
  EXPECT_TRUE(client.info().sender.empty());
  EXPECT_FALSE(client.disconnect());
  EXPECT_FALSE(client.disconnect());
}

TEST(WithoutMvn, AWrongSettingIsNamedBeforeAnythingIsOpened)
{
  Client client;
  Settings settings = onOwnPorts();
  settings.port = 0;
  EXPECT_EQ(client.connect(settings).code, ErrorCode::BAD_SETTINGS);
  for (const char * address : {"mvn", "192.0.2.1"}) { /* no address, and one of no computer */
    settings = onOwnPorts();
    settings.address = address;
    const Error error = client.connect(settings);
    EXPECT_EQ(error.code, ErrorCode::BAD_SETTINGS);
    EXPECT_NE(error.message.find(address), std::string::npos) << error.message;
  }
}

TEST(WithoutMvn, ItEndsInTimeAndCanBeTriedAgain)
{
  Client client;
  Settings settings = onOwnPorts();
  settings.connect_timeout = milliseconds(300);
  for (int i = 0; i < 3; ++i) {
    Error error;
    const auto time = timeOf([&] { error = client.connect(settings); });
    EXPECT_EQ(error.code, ErrorCode::NOTHING_ARRIVES) << error.message;
    EXPECT_GE(time, milliseconds(300));
    EXPECT_LT(time, milliseconds(300) + kMargin);
    EXPECT_FALSE(client.isConnected());
  }
}

TEST(WithoutMvn, APortInUseIsToldAtOnce)
{
  Client first;
  Client second;
  auto waits = std::async(std::launch::async, [&] { return first.connect(onOwnPorts()); });
  std::this_thread::sleep_for(milliseconds(200));
  Error error;
  EXPECT_LT(timeOf([&] { error = second.connect(onOwnPorts()); }), kMargin);
  EXPECT_EQ(error.code, ErrorCode::PORT_IN_USE) << error.message;
  EXPECT_LT(timeOf([&] { first.disconnect(); }), kMargin) << "disconnect() ends the connect()";
  EXPECT_EQ(waits.get().code, ErrorCode::CANCELLED);
}

TEST(WithoutMvn, ManyThreadsAtOnce)
{
  Client client;
  Settings settings = onOwnPorts();
  settings.connect_timeout = milliseconds(50);
  auto user = std::async(std::launch::async, [&] {
    for (int i = 0; i < 20; ++i) {
      EXPECT_TRUE(client.connect(settings));
    }
  });
  auto stopper = std::async(std::launch::async, [&] {
    for (int i = 0; i < 40; ++i) {
      client.disconnect();
      std::this_thread::sleep_for(milliseconds(20));
    }
  });
  JointAngles angles;
  while (user.wait_for(milliseconds(1)) != std::future_status::ready) {
    EXPECT_FALSE(client.getLatest(angles));
    EXPECT_FALSE(client.isConnected());
    EXPECT_EQ(client.report().health, Health::ERROR);
    EXPECT_TRUE(client.info().types.empty());
  }
  stopper.get();
}

/* -- With datagrams of the test ----------------- */

/** @brief A client that hears what the test sends. */
class ReceivingTest : public testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_FALSE(mvn_.open("127.0.0.1", 0));
    client_.onError([this](const Error & error) { note(error.message); });
    client_.onWarning([this](const std::string & text) { note(text); });
  }

  /** @brief Asks for the segments and the joint angles. */
  void wantBoth()
  {
    client_.onSegments([this](const Segments & segments) {
      last_segments_ = segments.time;
      ++segments_;
    });
    client_.onJointAngles([this](const JointAngles & angles) {
      if (angles.time == last_segments_) {
        ++same_time_;
      }
      ++angles_;
      if (throws_) {
        throw std::runtime_error("the disk is full");
      }
    });
  }

  /** @brief Writes down what onError() and onWarning() heard. */
  void note(const std::string & text)
  {
    const std::lock_guard lock(mutex_);
    heard_.push_back(text);
  }

  /** @brief Copies what was heard so far. */
  std::vector<std::string> heard()
  {
    const std::lock_guard lock(mutex_);
    return heard_;
  }

  /** @brief True when one of the texts has this part. */
  bool hasHeard(const std::string & part)
  {
    const std::lock_guard lock(mutex_);
    return std::any_of(heard_.begin(), heard_.end(), [&part](const std::string & text) {
      return text.find(part) != std::string::npos;
    });
  }

  /** @brief Sends the datagrams of one moment, and waits as MVN does at 240 Hz. */
  void send(bool is_new = true)
  {
    counter_ += is_new ? 1 : 0;
    std::vector<Bytes> bytes;
    if (has_segments_) {
      bytes.push_back(datagram("21", counter_, {{{1}, {0, 0, 1, 0, 0, 0, 0, 0, 0}}}));
      bytes.push_back(datagram("22", counter_, {{{1}, {1, 0, 0, 0, 0, 0, 0, 0, 0, 0}}}));
    }
    if (has_angles_) {
      bytes.push_back(datagram("20", counter_, {{{point(16, 2), point(17, 1)}, {1, 2, 3}}}));
    }
    for (Bytes & one : bytes) {
      one[16] = character_;
      sendBytes(one);
    }
    std::this_thread::sleep_for(milliseconds(4));
  }

  /** @brief Sends one datagram. */
  void sendBytes(const Bytes & bytes)
  {
    EXPECT_FALSE(mvn_.send({bytes.begin(), bytes.end()}, "127.0.0.1", onOwnPorts().port));
  }

  /** @brief Sends until something is true, for a limited time. */
  bool sendUntil(const std::function<bool()> & condition, bool is_new = true)
  {
    const Clock::time_point until = Clock::now() + milliseconds(5000);
    while (!condition()) {
      if (Clock::now() >= until) {
        return false;
      }
      send(is_new);
    }
    return true;
  }

  /** @brief Connects while the test sends. */
  Error connect(const Settings & settings = onOwnPorts(), bool is_new = true)
  {
    auto answer = std::async(std::launch::async, [&] { return client_.connect(settings); });
    sendUntil(
      [&] { return answer.wait_for(milliseconds(0)) == std::future_status::ready; }, is_new);
    return answer.get();
  }

  UdpPort mvn_;                     /**< sends */
  std::uint32_t counter_{0};        /**< of the last moment */
  std::uint8_t character_{0};       /**< which person is sent */
  bool has_segments_{true};         /**< the segments are sent */
  bool has_angles_{true};           /**< the joint angles are sent */
  std::atomic<bool> throws_{false}; /**< the callback fails */
  Clock::time_point last_segments_; /**< time of the last segments */
  std::atomic<int> segments_{0};    /**< calls of the callback */
  std::atomic<int> angles_{0};      /**< the same */
  std::atomic<int> same_time_{0};   /**< angles with the time of the segments before them */
  std::mutex mutex_;                /**< protects the next one */
  std::vector<std::string> heard_;  /**< errors and warnings */
  Client client_;                   /**< what is tested; the last member: it ends first */
};

TEST_F(ReceivingTest, EachKindComesByItselfWithTheSameTime)
{
  wantBoth();
  const Error error = connect();
  ASSERT_FALSE(error) << error.message;
  EXPECT_TRUE(client_.isConnected());
  EXPECT_EQ(client_.connect(onOwnPorts()).code, ErrorCode::ALREADY_CONNECTED);
  EXPECT_EQ(angles_, 0) << "not before startStreaming()";
  JointAngles angles;
  EXPECT_TRUE(client_.getLatest(angles)) << "but this works";
  EXPECT_EQ(angles.joints.size(), 22U);
  CenterOfMass center;
  EXPECT_FALSE(client_.getLatest(center)) << "MVN does not send it";

  ASSERT_FALSE(client_.startStreaming());
  EXPECT_TRUE(std::isnan(client_.report().rate)) << "it is not known yet";
  const Clock::time_point end = Clock::now() + milliseconds(2200); /* longer than the RateMeter */
  ASSERT_TRUE(sendUntil([end] { return Clock::now() > end; }));
  EXPECT_GE(angles_, 50);
  EXPECT_GE(same_time_, angles_ - 2);
  const Report report = client_.report();
  EXPECT_EQ(report.health, Health::GOOD) << report.message;
  EXPECT_GT(report.rate, 50.0);
  ASSERT_EQ(report.streams.size(), kKinds);
  EXPECT_TRUE(report.streams[0].is_here);
  EXPECT_TRUE(report.streams[0].is_wanted);
  EXPECT_FALSE(report.streams[2].is_wanted);
  EXPECT_LT(report.streams[0].age, 1.0);
  EXPECT_GT(report.streams[0].arrived, 0.98);
  EXPECT_TRUE(std::isnan(report.streams[2].arrived)) << "it does not come at all";

  const StreamInfo info = client_.info();
  EXPECT_EQ(info.sender, "127.0.0.1");
  EXPECT_EQ(info.types, (std::vector<int>{20, 21, 22}));
  EXPECT_EQ(info.characters, std::vector<int>{0});

  ASSERT_FALSE(client_.stopStreaming());
  const int before = angles_;
  for (int i = 0; i < 20; ++i) {
    send();
  }
  EXPECT_EQ(angles_, before) << "after stopStreaming() nothing comes";
  EXPECT_TRUE(heard().empty());
}

TEST_F(ReceivingTest, WhatIsNotOnInMvnIsNamed)
{
  wantBoth();
  has_angles_ = false;
  const Error error = connect();
  EXPECT_EQ(error.code, ErrorCode::NOT_STREAMED);
  EXPECT_NE(error.message.find("without: Joint Angles."), std::string::npos) << error.message;
  EXPECT_FALSE(client_.isConnected());

  Settings settings = onOwnPorts();
  settings.critical = {"segments"};
  ASSERT_FALSE(connect(settings));
  const Report report = client_.report();
  EXPECT_EQ(report.health, Health::WARNING);
  EXPECT_EQ(report.warning, "MVN does not send: Joint Angles.");
  has_angles_ = true;
  EXPECT_TRUE(sendUntil([this] { return client_.report().health == Health::GOOD; }));
}

TEST_F(ReceivingTest, OnlyWhatIsWantedCanBeCritical)
{
  wantBoth();
  Settings settings = onOwnPorts();
  settings.critical = {"points"};
  const Error error = client_.connect(settings);
  EXPECT_EQ(error.code, ErrorCode::BAD_SETTINGS);
  EXPECT_NE(error.message.find("switched on: segments, joint_angles."), std::string::npos)
    << error.message;
}

TEST_F(ReceivingTest, WithoutCallbacksAnyDataIsEnough)
{
  has_segments_ = false;
  ASSERT_FALSE(connect());
  JointAngles angles;
  EXPECT_TRUE(client_.getLatest(angles));
  Segments segments;
  EXPECT_FALSE(client_.getLatest(segments));
}

TEST_F(ReceivingTest, AnotherPersonIsNamed)
{
  wantBoth();
  character_ = 3;
  const Error error = connect();
  EXPECT_EQ(error.code, ErrorCode::NOT_STREAMED);
  EXPECT_NE(error.message.find("character 3, but not 0"), std::string::npos) << error.message;
  EXPECT_EQ(client_.info().characters, std::vector<int>{3});
  Settings settings = onOwnPorts();
  settings.character = 3;
  EXPECT_FALSE(connect(settings));
}

TEST_F(ReceivingTest, SomethingElseOnThePortIsNoMvn)
{
  Settings settings = onOwnPorts();
  settings.connect_timeout = milliseconds(300);
  auto answer = std::async(std::launch::async, [&] { return client_.connect(settings); });
  while (answer.wait_for(milliseconds(5)) != std::future_status::ready) {
    sendBytes({'h', 'e', 'l', 'l', 'o'});
  }
  EXPECT_EQ(answer.get().code, ErrorCode::WRONG_DATA);
}

TEST_F(ReceivingTest, ACriticalKindThatStaysAwayIsAnErrorAndTheOtherGoesOn)
{
  wantBoth();
  Settings settings = onOwnPorts();
  settings.critical = {"joint_angles"};
  ASSERT_FALSE(connect(settings));
  ASSERT_FALSE(client_.startStreaming());
  has_angles_ = false;
  EXPECT_TRUE(sendUntil([this] { return hasHeard("not send any more: Joint Angles."); }));
  const int before = segments_;
  EXPECT_TRUE(sendUntil([&] { return segments_ > before + 50; }));
  EXPECT_EQ(client_.report().health, Health::ERROR);
  has_angles_ = true;
  EXPECT_TRUE(sendUntil([this] { return client_.report().health == Health::GOOD; }));
  EXPECT_EQ(heard().size(), 1U);
}

TEST_F(ReceivingTest, AKindThatIsNotCriticalIsOnlyAWarning)
{
  wantBoth();
  Settings settings = onOwnPorts();
  settings.critical = {"none"};
  ASSERT_FALSE(connect(settings));
  has_angles_ = false;
  EXPECT_TRUE(sendUntil([this] { return client_.report().health == Health::WARNING; }));
  EXPECT_TRUE(heard().empty());
  std::this_thread::sleep_for(milliseconds(500));
  EXPECT_TRUE(hasHeard("MVN is silent")) << "without any data it is always an error";
  EXPECT_EQ(client_.report().health, Health::ERROR);
}

TEST_F(ReceivingTest, SilenceAndAPauseAreDifferentAndEndByThemselves)
{
  wantBoth();
  ASSERT_FALSE(connect());
  std::this_thread::sleep_for(milliseconds(500));
  EXPECT_TRUE(hasHeard("MVN is silent"));
  EXPECT_EQ(client_.report().health, Health::ERROR);
  EXPECT_TRUE(client_.isConnected());
  EXPECT_TRUE(sendUntil([this] { return client_.report().health == Health::GOOD; }));

  EXPECT_TRUE(sendUntil([this] { return hasHeard("MVN is paused"); }, false));
  EXPECT_EQ(client_.report().health, Health::ERROR);
  EXPECT_TRUE(sendUntil([this] { return client_.report().health == Health::GOOD; }));
}

TEST_F(ReceivingTest, AMvnThatIsPausedAtTheStartIsNamed)
{
  wantBoth();
  Settings settings = onOwnPorts();
  settings.connect_timeout = milliseconds(1500);
  send();
  const Error error = connect(settings, false);
  EXPECT_EQ(error.code, ErrorCode::PAUSED) << error.message;
}

TEST_F(ReceivingTest, ASecondComputerIsLeftOut)
{
  UdpPort other;
  if (other.open("127.0.0.2", 0)) {
    GTEST_SKIP() << "this system has only one address of its own";
  }
  wantBoth();
  ASSERT_FALSE(connect());
  ASSERT_FALSE(client_.startStreaming());
  const Bytes wrong = datagram("20", 100'000, {{{point(16, 2), point(17, 1)}, {1, 2, 3}}});
  EXPECT_FALSE(other.send({wrong.begin(), wrong.end()}, "127.0.0.1", onOwnPorts().port));
  EXPECT_TRUE(sendUntil([this] { return hasHeard("left out: 127.0.0.2"); }));
}

TEST_F(ReceivingTest, ACallbackThatThrowsIsAWarningWithItsText)
{
  wantBoth();
  throws_ = true;
  ASSERT_FALSE(connect());
  ASSERT_FALSE(client_.startStreaming());
  ASSERT_TRUE(sendUntil([&] { return angles_ > 10; })) << "the client goes on";
  const Report report = client_.report();
  EXPECT_EQ(report.health, Health::WARNING);
  EXPECT_NE(report.message.find("failed: the disk is full."), std::string::npos) << report.message;
  EXPECT_GE(report.callback_errors, 10U);
}

TEST_F(ReceivingTest, WhatWaitsIsNotPossibleInACallback)
{
  std::atomic<int> refused{0};
  client_.onJointAngles([&](const JointAngles &) {
    Attributes answer;
    for (const Error & error :
         {client_.disconnect(), client_.connect({}), client_.stopStreaming(), client_.addMarker(),
          client_.ask("Identify", {}, answer)}) {
      refused += error.code == ErrorCode::WRONG_THREAD ? 1 : 0;
    }
  });
  ASSERT_FALSE(connect());
  ASSERT_FALSE(client_.startStreaming());
  EXPECT_TRUE(sendUntil([&] { return refused >= 5; }));
  EXPECT_EQ(refused % 5, 0);
}

TEST_F(ReceivingTest, TheRemoteControlGetsItsAnswer)
{
  ASSERT_FALSE(connect());
  EXPECT_EQ(client_.addMarker("step").code, ErrorCode::NO_ANSWER) << "nobody is there";

  /* A remote control with the answers of the manual. */
  asio::io_context io;
  asio::ip::udp::socket remote(
    io,
    {asio::ip::make_address("127.0.0.1"), static_cast<std::uint16_t>(onOwnPorts().remote_port)});
  remote.non_blocking(true);
  std::atomic<bool> is_recording{false};
  std::atomic<bool> is_ending{false};
  std::string got;
  auto mvn = std::async(std::launch::async, [&] {
    while (!is_ending) {
      std::string text(1000, ' ');
      asio::ip::udp::endpoint from;
      std::error_code code;
      text.resize(remote.receive_from(asio::buffer(text), from, 0, code));
      std::string answer;
      if (text.find("<SessionStatusReq") == 0) {
        answer = std::string("<SessionStatusAck isRecording=\"") +
                 (is_recording ? "TRUE" : "FALSE") + "\" isPlaying=\"FALSE\" />";
      } else if (text.find("<AddMarkerReq") == 0) {
        got = text;
        answer = "<AddMarkerAck />";
      } else if (text.find("<StartRecordingReq") == 0) {
        answer = "<StartRecordingAck Result=\"FALSE\" Reason=\"No suit\" />";
      } else if (text.find("<StopRecordingReq") == 0) {
        answer = "<StopRecordingAck Result=\"TRUE\" />";
      }
      if (!answer.empty()) {
        remote.send_to(asio::buffer(answer), from);
      }
      std::this_thread::sleep_for(milliseconds(1));
    }
  });
  const auto call = [this](const std::function<Error()> & function) {
    auto result = std::async(std::launch::async, function);
    sendUntil([&] { return result.wait_for(milliseconds(0)) == std::future_status::ready; });
    return result.get();
  };
  EXPECT_EQ(call([this] { return client_.addMarker("step"); }).code, ErrorCode::NOT_RECORDING);
  EXPECT_TRUE(got.empty()) << "a marker without a recording is not sent";
  is_recording = true;
  EXPECT_FALSE(call([this] { return client_.addMarker("step"); }));
  EXPECT_FALSE(call([this] { return client_.stopRecording(); }));
  const Error refused = call([this] { return client_.startRecording("day_1"); });
  EXPECT_EQ(refused.code, ErrorCode::REFUSED);
  EXPECT_NE(refused.message.find("No suit"), std::string::npos) << refused.message;
  is_ending = true;
  mvn.get();
  EXPECT_EQ(got, "<AddMarkerReq Text=\"step\" />");
}

}  // namespace
}  // namespace xsens_mvn_client
