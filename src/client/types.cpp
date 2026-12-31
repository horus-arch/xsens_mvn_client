/**
 * @file types.cpp
 * @brief The check of the settings.
 */

#include "xsens_mvn_client/types.hpp"

#include <cmath>
#include <utility>

#include "client/critical.hpp"
#include "connection/stream.hpp"

namespace xsens_mvn_client
{
namespace
{

using std::chrono::milliseconds;

constexpr int kLastPort = 65535;    /**< of UDP */
constexpr int kLastCharacter = 255; /**< it has one byte in the stream */

/**
 * @brief Makes the error of a setting.
 * @param text Its name, and what is possible.
 * @return The error.
 */
Error bad(std::string text)
{
  return {ErrorCode::BAD_SETTINGS, std::move(text)};
}

/**
 * @brief Checks the number of a port.
 * @param port The number.
 * @return True when it is possible.
 */
bool isPort(int port)
{
  return port >= 1 && port <= kLastPort;
}

}  // namespace

Error check(const Settings & settings)
{
  if (!isPort(settings.port)) {
    return bad("port must be 1 to 65535.");
  }
  if (!isPort(settings.remote_port)) {
    return bad("remote_port must be 1 to 65535.");
  }
  if (settings.character < 0 || settings.character > kLastCharacter) {
    return bad("character must be 0 to 255.");
  }
  if (settings.connect_timeout <= milliseconds(0)) {
    return bad("connect_timeout must be more than 0.");
  }
  if (settings.lost_timeout <= milliseconds(0)) {
    return bad("lost_timeout must be more than 0.");
  }
  if (!(settings.magnetic_unit >= 0.0) || !std::isfinite(settings.magnetic_unit)) {
    return bad("magnetic_unit must be 0 or more.");
  }
  return checkCritical(settings.critical, {kKindNames.begin(), kKindNames.end()});
}

}  // namespace xsens_mvn_client
