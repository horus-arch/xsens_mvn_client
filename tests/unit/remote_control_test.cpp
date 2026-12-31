/**
 * @file remote_control_test.cpp
 * @brief The text of the commands, and the answers of MVN.
 */

#include "connection/remote_control.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <future>
#include <string>
#include <system_error>

#include <asio/buffer.hpp>
#include <asio/io_context.hpp>
#include <asio/ip/udp.hpp>

namespace xsens_mvn_client
{
namespace
{

TEST(RemoteControl, WritesACommandAsInTheManual)
{
  EXPECT_EQ(writeCommand("SessionStatus", {}), "<SessionStatusReq />");
  EXPECT_EQ(
    writeCommand("StartRecording", {{"SessionName", "C:/MVN/day_1"}, {"StartTime", "13 46 13"}}),
    R"(<StartRecordingReq SessionName="C:/MVN/day_1" StartTime="13 46 13" />)");
  EXPECT_EQ(
    writeCommand("AddMarker", {{"Text", R"(a "b" <c> & d)"}}),
    R"(<AddMarkerReq Text="a &quot;b&quot; &lt;c&gt; &amp; d" />)");
}

TEST(RemoteControl, ReadsTheAnswer)
{
  Attributes answer;
  ASSERT_TRUE(readAnswer(
    R"(<StartRecordingAck Result="FALSE" Reason="No &quot;suit&quot; = none" />)", "StartRecording",
    answer));
  EXPECT_EQ(answer, (Attributes{{"Result", "FALSE"}, {"Reason", "No \"suit\" = none"}}));
  ASSERT_TRUE(readAnswer("<AddMarkerAck />\n", "AddMarker", answer));
  EXPECT_TRUE(answer.empty());
  ASSERT_TRUE(readAnswer("<AddMarkerAck/>", "AddMarker", answer));
  ASSERT_TRUE(readAnswer(
    "<IdentifyAck\n  InstanceName = \"MVN\">\n<Address VALUE=\"192.168.3.4\" />\n</IdentifyAck>",
    "Identify", answer));
  EXPECT_EQ(answer, (Attributes{{"InstanceName", "MVN"}})) << "only the first tag";
}

TEST(RemoteControl, WhatIsCutOffOrSomethingElseIsNoCrash)
{
  Attributes answer;
  EXPECT_FALSE(readAnswer("", "AddMarker", answer));
  EXPECT_FALSE(readAnswer("<StopRecordingAck Result=\"TRUE\" />", "AddMarker", answer));
  const std::string whole = R"(<StopRecordingAck Result="TRUE" Reason="&quot;" />)";
  for (std::size_t size = 0; size <= whole.size(); ++size) {
    readAnswer(whole.substr(0, size), "StopRecording", answer);
  }
  EXPECT_EQ(answer.at("Result"), "TRUE");
}

TEST(RemoteControl, AsksAWholeNetworkToo)
{
  asio::io_context io;
  asio::ip::udp::socket mvn(io, {asio::ip::udp::v4(), 0});
  auto answering = std::async(std::launch::async, [&mvn] {
    std::string text(1000, ' ');
    asio::ip::udp::endpoint from;
    text.resize(mvn.receive_from(asio::buffer(text), from));
    mvn.send_to(asio::buffer(std::string("<IdentifyAck InstanceName=\"lab\"/>")), from);
  });
  Attributes answer;
  RemoteControl remote("127.255.255.255", mvn.local_endpoint().port());
  const Error error = remote.ask("Identify", {}, answer, std::chrono::seconds(2));
  EXPECT_FALSE(error) << error.message;
  EXPECT_EQ(answer["InstanceName"], "lab");
  std::error_code ignored;
  mvn.shutdown(asio::socket_base::shutdown_both, ignored); /* ends the wait when nothing came */
}

}  // namespace
}  // namespace xsens_mvn_client
