/**
 * @file settings_test.cpp
 * @brief Settings that are not possible are refused with their name.
 */

#include <gtest/gtest.h>

#include <string>

#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{
namespace
{

using std::chrono::milliseconds;

TEST(Settings, TheDefaultsArePossible)
{
  EXPECT_FALSE(check({}));
}

TEST(Settings, AWrongOneIsNamed)
{
  const auto refuses = [](auto change, const std::string & name) {
    Settings settings;
    change(settings);
    const Error error = check(settings);
    EXPECT_EQ(error.code, ErrorCode::BAD_SETTINGS) << name;
    EXPECT_EQ(error.message.rfind(name + " must be", 0), 0U) << error.message;
  };
  refuses([](Settings & s) { s.port = 0; }, "port");
  refuses([](Settings & s) { s.port = 70000; }, "port");
  refuses([](Settings & s) { s.remote_port = -1; }, "remote_port");
  refuses([](Settings & s) { s.character = -1; }, "character");
  refuses([](Settings & s) { s.character = 256; }, "character");
  refuses([](Settings & s) { s.connect_timeout = milliseconds(0); }, "connect_timeout");
  refuses([](Settings & s) { s.lost_timeout = milliseconds(0); }, "lost_timeout");
  refuses([](Settings & s) { s.critical = {"joints"}; }, "critical");
  refuses([](Settings & s) { s.magnetic_unit = -1.0; }, "magnetic_unit");
  refuses([](Settings & s) { s.magnetic_unit = kNaN; }, "magnetic_unit");
}

}  // namespace
}  // namespace xsens_mvn_client
