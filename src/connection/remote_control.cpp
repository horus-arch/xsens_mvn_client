/**
 * @file remote_control.cpp
 * @brief The remote control of MVN: one command, one answer.
 */

#include "connection/remote_control.hpp"

#include <array>
#include <cstddef>
#include <string_view>
#include <utility>

#include "connection/udp_port.hpp"

namespace xsens_mvn_client
{
namespace
{

/** @brief The characters that a value cannot have, and what is written for them, as in XML. */
constexpr std::array<std::pair<char, std::string_view>, 4> kSpecial{
  {{'&', "&amp;"}, {'"', "&quot;"}, {'<', "&lt;"}, {'>', "&gt;"}}};

/**
 * @brief Writes a value.
 * @param value The value.
 * @return The same, for between two quotes.
 */
std::string escaped(const std::string & value)
{
  std::string text;
  for (const char letter : value) {
    std::string_view written(&letter, 1);
    for (const auto & [special, name] : kSpecial) {
      written = letter == special ? name : written;
    }
    text += written;
  }
  return text;
}

/**
 * @brief Reads a value.
 * @param text What is between two quotes.
 * @return The value.
 */
std::string unescaped(const std::string & text)
{
  std::string value;
  for (std::size_t at = 0; at < text.size();) {
    char letter = text[at];
    std::size_t size = 1;
    for (const auto & [special, name] : kSpecial) {
      if (text.compare(at, name.size(), name) == 0) {
        letter = special;
        size = name.size();
      }
    }
    value += letter;
    at += size;
  }
  return value;
}

}  // namespace

std::string writeCommand(const std::string & command, const Attributes & attributes)
{
  std::string text = "<" + command + "Req";
  for (const auto & [name, value] : attributes) {
    text += " " + name + "=\"" + escaped(value) + "\"";
  }
  return text + " />";
}

bool readAnswer(const std::string & text, const std::string & command, Attributes & answer)
{
  const std::string begin = "<" + command + "Ack";
  std::size_t at = text.find(begin);
  if (at == std::string::npos) {
    return false;
  }
  at += begin.size();
  constexpr const char * kSpaces = " \t\r\n";
  answer.clear();
  while (true) { /* one attribute after the other, up to the end of the first tag */
    const std::size_t name = text.find_first_not_of(kSpaces, at);
    const std::size_t open = text.find('"', at);
    const std::size_t equal = text.find('=', at);
    const std::size_t close = open == std::string::npos ? open : text.find('"', open + 1);
    if (close == std::string::npos || equal > open || text.find('>', at) < open) {
      return true;
    }
    const std::size_t name_end = text.find_first_of(std::string(kSpaces) + "=", name);
    answer[text.substr(name, name_end - name)] = unescaped(text.substr(open + 1, close - open - 1));
    at = close + 1;
  }
}

RemoteControl::RemoteControl(std::string address, int port)
: address_(std::move(address)), port_(port)
{
}

Error RemoteControl::ask(
  const std::string & command, const Attributes & attributes, Attributes & answer,
  std::chrono::milliseconds longest)
{
  const Clock::time_point until = Clock::now() + longest;
  /* The manual does not say to which port MVN answers: to ours, or to one with its own number.
   * With the same number here both are right. */
  UdpPort port;
  Error error = port.open("0.0.0.0", port_);
  if (error) {
    error = port.open("0.0.0.0", 0);
  }
  if (!error) {
    error = port.send(writeCommand(command, attributes), address_, port_);
  }
  Bytes bytes;
  while (!error && Clock::now() < until) {
    error = port.read(bytes, until);
    if (!readAnswer({bytes.begin(), bytes.end()}, command, answer)) {
      continue;
    }
    const auto result = answer.find("Result");
    if (result == answer.end() || result->second == "TRUE") {
      return {};
    }
    const auto reason = answer.find("Reason");
    return {
      ErrorCode::REFUSED, "MVN did not do it (" + command + ")" +
                            (reason == answer.end() ? "." : ": " + reason->second + ".")};
  }
  if (error.code == ErrorCode::BAD_SETTINGS) {
    return error;
  }
  return {
    ErrorCode::NO_ANSWER,
    "The remote control of MVN does not answer at " + address_ + ", port " + std::to_string(port_) +
      ". Switch the Remote Control on in the preferences of MVN, and look at the firewall there."};
}

}  // namespace xsens_mvn_client
