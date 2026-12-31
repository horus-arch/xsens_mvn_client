/**
 * @file critical.hpp
 * @brief Reads the setting `critical`: what must work.
 */

#pragma once

#include <string>
#include <vector>

#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

/**
 * @brief Checks the setting.
 * @param critical "all" or "none" alone, or some of the names.
 * @param names All that is switched on.
 * @return BAD_SETTINGS with what is possible, or nothing.
 */
[[nodiscard]] Error checkCritical(
  const std::vector<std::string> & critical, const std::vector<std::string> & names);

/**
 * @brief Finds out if something must work.
 * @param critical The setting; checked before.
 * @param name What it is about.
 * @return True when it must work.
 */
[[nodiscard]] bool isCritical(const std::vector<std::string> & critical, const std::string & name);

}  // namespace xsens_mvn_client
