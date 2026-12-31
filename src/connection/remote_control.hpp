/**
 * @file remote_control.hpp
 * @brief The remote control of MVN: one command, one answer.
 *
 * MVN listens on a port of its own. A command is one datagram of text, its answer another one:
 *
 *     <AddMarkerReq Text="step" />    <AddMarkerAck />
 *
 * Nearly every answer has `Result`, `TRUE` or `FALSE`, and some have `Reason`.
 */

#pragma once

#include <string>

#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

/**
 * @brief Writes a command.
 * @param command Its name, without `Req`.
 * @param attributes What goes with it.
 * @return The text for MVN.
 */
std::string writeCommand(const std::string & command, const Attributes & attributes);

/**
 * @brief Reads the answer to a command.
 * @param text What came.
 * @param command The name of the command, without `Req`.
 * @param answer Gets the attributes of the answer.
 * @return False when it is something else.
 */
bool readAnswer(const std::string & text, const std::string & command, Attributes & answer);

/** @brief The remote control of one MVN. */
class RemoteControl
{
public:
  /**
   * @brief Remembers where MVN is. Nothing is sent.
   * @param address Address of its computer.
   * @param port The port of its remote control.
   */
  RemoteControl(std::string address, int port);

  /**
   * @brief Sends a command and waits for its answer.
   * @param command Its name, without `Req`.
   * @param attributes What goes with it.
   * @param answer Gets the attributes of the answer.
   * @param longest Longest wait.
   * @return NO_ANSWER, REFUSED or another error, or nothing.
   */
  Error ask(
    const std::string & command, const Attributes & attributes, Attributes & answer,
    std::chrono::milliseconds longest);

private:
  std::string address_; /**< address of the computer with MVN */
  int port_;
};

}  // namespace xsens_mvn_client
