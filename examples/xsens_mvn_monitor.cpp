/**
 * @file xsens_mvn_monitor.cpp
 * @brief Prints what MVN sends, once per second, until Ctrl-C. An example to start from.
 *
 *   xsens_mvn_monitor           listens on port 9763
 *   xsens_mvn_monitor 9764      listens on another port
 */

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <future>
#include <string>
#include <thread>

#include <xsens_mvn_client/client.hpp>

namespace
{

using namespace std::chrono_literals;
namespace mvn = xsens_mvn_client;

constexpr double kDegrees = 180.0 / M_PI; /**< in one rad */

volatile std::sig_atomic_t stop = 0; /**< Ctrl-C was pressed */

/**
 * @brief Prints an error.
 * @param error The error.
 * @return The number for the end of the program: 0 without an error.
 */
int finish(const mvn::Error & error)
{
  if (!error) {
    return 0;
  }
  std::fprintf(stderr, "%s\n", error.message.c_str());
  return 1;
}

/**
 * @brief Connects.
 * @param client The client.
 * @param settings The settings.
 * @return An error, or nothing.
 */
mvn::Error connect(mvn::Client & client, const mvn::Settings & settings)
{
  /* In another thread, so that Ctrl-C can end the waiting. */
  std::future<mvn::Error> connecting =
    std::async(std::launch::async, [&] { return client.connect(settings); });
  while (connecting.wait_for(100ms) != std::future_status::ready) {
    if (stop != 0) {
      client.disconnect();
    }
  }
  return connecting.get();
}

/**
 * @brief Prints the last of each kind.
 * @param client The client.
 */
void print(const mvn::Client & client)
{
  mvn::Segments segments;
  if (client.getLatest(segments)) {
    const mvn::Vector3 & pelvis = segments.body.front().position;
    std::printf("  pelvis %6.2f %6.2f %6.2f m\n", pelvis[0], pelvis[1], pelvis[2]);
  }
  mvn::JointAngles angles;
  if (client.getLatest(angles)) {
    std::printf(" "); /* the angles in the sagittal plane */
    for (const mvn::Joint & joint : angles.joints) {
      if (joint.name == "right_hip" || joint.name == "right_knee" || joint.name == "right_ankle") {
        std::printf(" %s %4.0f", std::string(joint.name).c_str(), joint.sagittal * kDegrees);
      }
    }
    std::puts(" degrees");
  }
}

}  // namespace

/**
 * @brief The program.
 * @param argc Number of words of the command.
 * @param argv The words: the port.
 * @return 0 when all is well.
 */
int main(int argc, char ** argv)
{
  std::signal(SIGINT, [](int) { stop = 1; });
  mvn::Settings settings; /* all of them are explained in types.hpp */
  settings.port = argc > 1 ? std::atoi(argv[1]) : settings.port;

  /* Without callbacks: getLatest() is enough here, and connect() waits for nothing special. To get
   * all the data, set for example onJointAngles() before connect(). */
  mvn::Client client;
  client.onError([](const mvn::Error & error) { finish(error); });
  client.onWarning([](const std::string & text) { std::fprintf(stderr, "%s\n", text.c_str()); });
  std::printf("Waiting for MVN on port %d.\n", settings.port);
  if (const mvn::Error error = connect(client, settings); error) {
    return finish(error);
  }

  while (stop == 0 && client.isConnected()) {
    std::this_thread::sleep_for(1s);
    for (const mvn::StreamReport & stream : client.report().streams) {
      if (stream.is_here) {
        std::printf("%s %.0f Hz; ", std::string(stream.name).c_str(), stream.rate);
      }
    }
    std::puts("");
    print(client);
  }
  return finish(client.disconnect());
}
