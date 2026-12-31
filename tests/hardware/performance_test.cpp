/**
 * @file performance_test.cpp
 * @brief Measures how fast and how regularly the data comes from MVN.
 *
 *   performance_test                                on the usual port, for 30 s
 *   performance_test --port 9764 --seconds 300      on another one, and for longer
 *   performance_test --remote 192.168.1.255         where the Remote Control of MVN is asked
 *   performance_test --save /tmp/results            another folder than performance_results
 *
 * The way of the data has two layers here, and each one is measured:
 *
 *   MVN --[network]--> computer --[this library]--> your callback
 *
 * The clock of the computer with MVN is another one. So the layer of the network is how much longer
 * a moment took than the last fast ones: the shortest delay, and the one inside MVN, are not in it.
 * For it the test records twice: once with the time as the library finds it, and once with the time
 * of the arrival, each for half of the time.
 * The limits are at the top of this file.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "results.hpp"
#include "xsens_mvn_client/client.hpp"

namespace xsens_mvn_client::test
{
namespace
{

using Milliseconds = std::chrono::duration<double, std::milli>; /**< a time as a number */

/* The limits. First guesses, made without MVN: set them after the first runs with it. */
constexpr double kEnough = 0.98;   /**< part of the moments that must arrive */
constexpr double kAge = 25.0;      /**< p95 from Moment::time to your callback [ms] */
constexpr double kLibrary = 5.0;   /**< p99 from the first datagram to your callback [ms] */
constexpr double kAnswer = 1000.0; /**< longest answer of the remote control [ms] */

Settings the_settings;                          /**< what all tests use */
int the_duration = 30;                          /**< how long it measures [s] */
std::string the_folder = "performance_results"; /**< where the results go */

/** @brief One moment of one kind of data, and when the callback got it. */
struct Arrival
{
  Clock::time_point time;   /**< Moment::time */
  Clock::time_point called; /**< when the callback was called */
};

using Recording = std::array<std::vector<Arrival>, kKinds>; /**< what came, for each Kind */

/**
 * @brief Gives the time between two moments.
 * @param from The first.
 * @param to The second.
 * @return The time [ms].
 */
double between(Clock::time_point from, Clock::time_point to)
{
  return Milliseconds(to - from).count();
}

/**
 * @brief Makes a callback that writes down when it was called.
 * @param list Where it goes.
 * @return The callback.
 */
auto writeInto(std::vector<Arrival> & list)
{
  return [&list](const Moment & moment) { list.push_back({moment.time, Clock::now()}); };
}

/** @brief Two recordings, that all tests look at. */
class PerformanceTest : public testing::Test
{
protected:
  /** @brief Connects and records, twice. */
  static void SetUpTestSuite()
  {
    results_ = std::make_unique<Results>(the_folder, "xsens_mvn_client");
    results_->print("XSENS MVN PERFORMANCE TEST\n  Duration: %d s", the_duration);
    client_ = std::make_unique<Client>();
    ASSERT_NO_FATAL_FAILURE(record(TimeSource::ESTIMATE, estimates_));
    ASSERT_NO_FATAL_FAILURE(record(TimeSource::ARRIVAL, arrivals_));
  }

  /**
   * @brief Connects, and records all that MVN streams for half of the time. The connection stays.
   * @param source How the time of the data is found.
   * @param recording Gets it.
   */
  static void record(TimeSource source, Recording & recording)
  {
    client_->disconnect();
    for (std::vector<Arrival> & kind : recording) {
      kind.reserve(static_cast<std::size_t>(240 * (the_duration + 1)));
    }
    client_->onSegments(writeInto(recording[static_cast<std::size_t>(Kind::SEGMENTS)]));
    client_->onJointAngles(writeInto(recording[static_cast<std::size_t>(Kind::JOINT_ANGLES)]));
    client_->onCenterOfMass(writeInto(recording[static_cast<std::size_t>(Kind::CENTER_OF_MASS)]));
    client_->onSensors(writeInto(recording[static_cast<std::size_t>(Kind::SENSORS)]));
    client_->onPoints(writeInto(recording[static_cast<std::size_t>(Kind::POINTS)]));

    Settings settings = the_settings;
    settings.critical = {"none"};
    settings.time_source = source;
    const Clock::time_point start = Clock::now();
    const Error error = client_->connect(settings);
    ASSERT_FALSE(error) << error.message;
    results_->print(
      "  MVN at: %s\n  Connecting took: %.0f ms", client_->info().sender.c_str(),
      between(start, Clock::now()));

    ASSERT_FALSE(client_->startStreaming());
    const std::clock_t load = std::clock();
    std::this_thread::sleep_for(std::chrono::milliseconds(500 * the_duration));
    results_->print(
      "  Load: %.1f %% of one processor core",
      200.0 * static_cast<double>(std::clock() - load) / CLOCKS_PER_SEC / the_duration);
    ASSERT_FALSE(client_->stopStreaming()); /* after it, nobody writes the lists any more */
    report_ = client_->report();
    for (std::size_t i = 0; i < kKinds; ++i) {
      if (!recording.at(i).empty()) {
        names_[i] = report_.streams.at(i).name;
      }
    }
    ASSERT_FALSE(names_.empty());
  }

  /** @brief Disconnects, and saves the results. */
  static void TearDownTestSuite()
  {
    client_.reset();
    results_.reset();
  }

  /**
   * @brief Finds the times between the moments of each kind.
   * @param recording The recording.
   * @return The times of all kinds [ms].
   */
  static std::vector<double> intervals(const Recording & recording)
  {
    std::vector<double> all;
    for (const std::vector<Arrival> & kind : recording) {
      for (std::size_t i = 1; i < kind.size(); ++i) {
        all.push_back(between(kind[i - 1].time, kind[i].time));
      }
    }
    return all;
  }

  /** @brief Gives the usual time between two moments [ms]: MVN decides it. */
  static double period()
  {
    std::vector<double> all = intervals(arrivals_);
    std::sort(all.begin(), all.end());
    return all.empty() ? 0.0 : statisticsOf(all).mean;
  }

  static inline std::unique_ptr<Client> client_;           /**< the connection */
  static inline std::unique_ptr<Results> results_;         /**< the screen and the files */
  static inline Recording estimates_;                      /**< with the time of the library */
  static inline Recording arrivals_;                       /**< with the time of the arrival */
  static inline Report report_;                            /**< the last one */
  static inline std::map<std::size_t, std::string> names_; /**< of the kinds that came */
};

TEST_F(PerformanceTest, Rate)
{
  results_->begin("RATE", "moments that arrived; the part is over the last 2 s");
  for (const auto & [number, name] : names_) {
    const std::vector<Arrival> & kind = arrivals_.at(number);
    ASSERT_GT(kind.size(), 1U) << name;
    const double rate =
      1000.0 * static_cast<double>(kind.size() - 1) / between(kind.front().time, kind.back().time);
    const double arrived = report_.streams.at(number).arrived;
    results_->print(
      "  %s: %.2f Hz, %zu moments, %.1f %% of what MVN sends", name.c_str(), rate, kind.size(),
      100.0 * arrived);
    EXPECT_GE(arrived, kEnough) << name;
  }
}

TEST_F(PerformanceTest, JitterOfTheTime)
{
  results_->begin("JITTER OF THE TIME", "time between two moments, as the library finds it");
  const Statistics all =
    results_->add("interval", intervals(estimates_), {0.5 * period(), 1.5 * period()});
  EXPECT_NEAR(all.p50, period(), period() / 4);
}

TEST_F(PerformanceTest, JitterOfTheNetwork)
{
  results_->begin("JITTER OF THE ARRIVALS", "time between two arrivals of a kind at the computer");
  results_->add("arrival_interval", intervals(arrivals_), {0.5 * period(), 1.5 * period()});
}

TEST_F(PerformanceTest, AgeOfTheData)
{
  results_->begin(
    "AGE OF THE DATA", "from Moment::time to your callback: the network and this library");
  std::vector<double> ages;
  for (const std::vector<Arrival> & kind : estimates_) {
    for (const Arrival & one : kind) {
      ages.push_back(between(one.time, one.called));
    }
  }
  EXPECT_LT(results_->add("age", ages).p95, kAge);
}

TEST_F(PerformanceTest, LayerOfThisLibrary)
{
  results_->begin("THIS LIBRARY", "first datagram of a moment to your callback");
  for (const auto & [number, name] : names_) {
    std::vector<double> times;
    for (const Arrival & one : arrivals_.at(number)) {
      times.push_back(between(one.time, one.called));
    }
    EXPECT_LT(results_->add("library: " + name, times).p99, kLibrary) << name;
  }
}

TEST_F(PerformanceTest, SpreadOfTheKinds)
{
  if (names_.size() < 2) {
    GTEST_SKIP() << "MVN streams only one kind of data.";
  }
  results_->begin("SPREAD OF THE KINDS", "first to last callback of one moment");
  std::map<Clock::time_point, std::pair<Clock::time_point, Clock::time_point>> moments;
  for (const std::vector<Arrival> & kind : arrivals_) {
    for (const Arrival & one : kind) {
      const auto moment = moments.try_emplace(one.time, one.called, one.called).first;
      moment->second.first = std::min(moment->second.first, one.called);
      moment->second.second = std::max(moment->second.second, one.called);
    }
  }
  std::vector<double> spread;
  for (const auto & [time, moment] : moments) {
    spread.push_back(between(moment.first, moment.second));
  }
  EXPECT_LT(results_->add("spread", spread).p95, period());
}

TEST_F(PerformanceTest, AnswerOfTheRemoteControl)
{
  std::vector<double> times;
  for (int i = 0; i < 20; ++i) {
    Attributes answer;
    const Clock::time_point start = Clock::now();
    const Error error = client_->ask("SessionStatus", {}, answer);
    if (i == 0 && error.code == ErrorCode::NO_ANSWER) {
      GTEST_SKIP() << error.message;
    }
    ASSERT_FALSE(error) << error.message;
    times.push_back(between(start, Clock::now()));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  results_->begin("REMOTE CONTROL", "a question to MVN and its answer; a marker needs two of them");
  EXPECT_LT(results_->add("remote_control", times).max, kAnswer);
}

}  // namespace
}  // namespace xsens_mvn_client::test

/**
 * @brief Measures and prints the results.
 * @param argc Number of words of the command.
 * @param argv The words, see the top of this file.
 * @return 0 when all is within the limits.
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
    } else if (has_value && words[i] == "--seconds") {
      test::the_duration = std::max(1, std::atoi(words[i + 1].c_str()));
    } else if (has_value && words[i] == "--remote") {
      test::the_settings.remote_address = words[i + 1];
    } else if (has_value && words[i] == "--save") {
      test::the_folder = words[i + 1];
    } else {
      std::fprintf(
        stderr, "%s: only --port, --seconds, --remote and --save, with a value.\n",
        words[i].c_str());
      return 1;
    }
  }
  return RUN_ALL_TESTS();
}
