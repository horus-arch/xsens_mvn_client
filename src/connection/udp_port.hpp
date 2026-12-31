/**
 * @file udp_port.hpp
 * @brief A port of this computer, where every wait has an end. The only file that uses asio.
 */

#pragma once

#include <string>

#include "connection/datagram.hpp"
#include "xsens_mvn_client/types.hpp"
#include <asio/io_context.hpp>
#include <asio/ip/address.hpp>
#include <asio/ip/udp.hpp>

namespace xsens_mvn_client
{

/** @brief Sends and receives datagrams. Only one thread may use it at a time. */
class UdpPort
{
public:
  UdpPort();

  /**
   * @brief Begins to listen.
   * @param address A network card of this computer; `0.0.0.0` means all.
   * @param port The port; 0: any that is free.
   * @return PORT_IN_USE or BAD_SETTINGS, or nothing.
   */
  Error open(const std::string & address, int port);

  /** @brief Gives the port free. */
  void close();

  /**
   * @brief Waits for the next datagram.
   * @param bytes Gets its bytes; empty when none came: that is no error.
   * @param until Ends the wait.
   * @return LINK_LOST when the port has failed, or nothing.
   */
  Error read(Bytes & bytes, Clock::time_point until);

  /**
   * @brief Sends a text.
   * @param text The text.
   * @param address Address of the other computer.
   * @param port The port there.
   * @return BAD_SETTINGS or LINK_LOST, or nothing. That it was sent does not mean that it arrived.
   */
  Error send(const std::string & text, const std::string & address, int port);

  /**
   * @brief Says who sent the last datagram.
   * @return The address; empty when nothing came yet.
   */
  [[nodiscard]] const std::string & sender() const { return sender_; }

private:
  asio::io_context io_; /**< the work of asio; the socket needs it to the end */
  asio::ip::udp::socket socket_;
  asio::ip::udp::endpoint from_;     /**< who sent the last datagram */
  Bytes buffer_;                     /**< room for the largest datagram */
  std::string sender_;               /**< who sent last */
  asio::ip::address sender_address_; /**< the same, to compare it without making a text */
};

}  // namespace xsens_mvn_client
