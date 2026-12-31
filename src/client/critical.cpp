/**
 * @file critical.cpp
 * @brief Reads the setting `critical`: what must work.
 */

#include "client/critical.hpp"

#include <algorithm>

namespace xsens_mvn_client
{
namespace
{

/**
 * @brief Looks for a word in a list.
 * @param list The list.
 * @param word The word.
 * @return True when it is there.
 */
bool has(const std::vector<std::string> & list, const std::string & word)
{
  return std::find(list.begin(), list.end(), word) != list.end();
}

}  // namespace

Error checkCritical(
  const std::vector<std::string> & critical, const std::vector<std::string> & names)
{
  if (critical.size() == 1 && (has(critical, "all") || has(critical, "none"))) {
    return {};
  }
  const bool is_known = std::all_of(
    critical.begin(), critical.end(), [&](const auto & name) { return has(names, name); });
  if (is_known && !critical.empty()) {
    return {};
  }
  std::string text;
  for (const std::string & name : names) {
    text += (text.empty() ? "" : ", ") + name;
  }
  return {
    ErrorCode::BAD_SETTINGS,
    "critical must be all, none, or some of what is switched on: " + text + "."};
}

bool isCritical(const std::vector<std::string> & critical, const std::string & name)
{
  return has(critical, "all") || has(critical, name);
}

}  // namespace xsens_mvn_client
