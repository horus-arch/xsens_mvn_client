/**
 * @file udp_port.cpp
 * @brief A port of this computer, where every wait has an end.
 */

#include "connection/udp_port.hpp"

#include <cstddef>
#include <cstdint>
#include <system_error>

#include <asio/buffer.hpp>
#include <asio/error.hpp>

namespace xsens_mvn_client
{
namespace
{

constexpr std::size_t kLargestDatagram = 65536; /**< of UDP */
constexpr int kSocketBuffer = 1 << 20; /**< the system keeps this much when the thread is late */

/**
 * @brief Says for a person that the port has failed.
 * @param code The error of the system.
 * @return The error with its reason.
 */
Error failed(const std::error_code & code)
{
  return {ErrorCode::LINK_LOST, "The network port has failed (" + code.message() + ")."};
}

}  // namespace

UdpPort::UdpPort() : socket_(io_), buffer_(kLargestDatagram)
{
}

Error UdpPort::open(const std::string & address, int port)
{
  close();
  std::error_code code;
  const asio::ip::udp::endpoint endpoint(
    asio::ip::make_address(address, code), static_cast<std::uint16_t>(port));
  if (!code) {
    socket_.open(endpoint.protocol(), code);
  }
  if (!code) {
    std::error_code ignored; /* a smaller buffer works too */
    socket_.set_option(asio::socket_base::receive_buffer_size(kSocketBuffer), ignored);
    socket_.set_option(asio::socket_base::broadcast(true), ignored); /* send() to a network */
    socket_.bind(endpoint, code);
  }
  if (!code) {
    return {};
  }
  close();
  const std::string number = std::to_string(port);
  if (code == asio::error::address_in_use) {
    return {
      ErrorCode::PORT_IN_USE,
      "Port " + number +
        " is in use. Another program listens to MVN on this computer: close it, or choose another "
        "port here and in MVN."};
  }
  return {
    ErrorCode::BAD_SETTINGS, "Cannot listen on address " + address + ", port " + number + " (" +
                               code.message() +
                               "). The address must be one of this computer, or 0.0.0.0 for all."};
}

void UdpPort::close()
{
  std::error_code ignored;
  socket_.close(ignored);
  sender_.clear();
}

Error UdpPort::read(Bytes & bytes, Clock::time_point until)
{
  bytes.clear();
  bool is_done = false;
  std::error_code code;
  std::size_t count = 0;
  socket_.async_receive_from(
    asio::buffer(buffer_), from_, [&](const std::error_code & result, std::size_t size) {
      code = result;
      count = size;
      is_done = true;
    });
  io_.restart();
  io_.run_until(until);
  if (!is_done) { /* asio must let go of the variables above */
    std::error_code ignored;
    socket_.cancel(ignored);
    io_.run();
  }
  if (code == asio::error::operation_aborted) {
    return {};
  }
  if (code) {
    return failed(code);
  }
  if (sender_.empty() || from_.address() != sender_address_) {
    sender_address_ = from_.address();
    sender_ = sender_address_.to_string();
  }
  bytes.assign(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(count));
  return {};
}

Error UdpPort::send(const std::string & text, const std::string & address, int port)
{
  std::error_code code;
  const auto to = asio::ip::make_address(address, code);
  if (code) {
    return {ErrorCode::BAD_SETTINGS, "\"" + address + "\" is no address, as 192.168.1.10."};
  }
  socket_.send_to(
    asio::buffer(text), asio::ip::udp::endpoint(to, static_cast<std::uint16_t>(port)), 0, code);
  return code ? failed(code) : Error{};
}

}  // namespace xsens_mvn_client
