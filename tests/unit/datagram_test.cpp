/**
 * @file datagram_test.cpp
 * @brief The bytes of one datagram.
 */

#include "connection/datagram.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "bytes.hpp"

namespace xsens_mvn_client
{
namespace
{

/** @brief An item for each type with the size that MVN sends. */
const std::vector<std::pair<std::string, ItemBytes>> kEachType{
  {"02", {{1}, {1, 2, 3, 1, 0, 0, 0}}},
  {"03", {{point(1, 2)}, {1, 2, 3}}},
  {"20", {{point(16, 2), point(17, 1)}, {1, 2, 3}}},
  {"21", {{1}, {1, 2, 3, 4, 5, 6, 7, 8, 9}}},
  {"22", {{1}, {1, 0, 0, 0, 5, 6, 7, 8, 9, 10}}},
  {"23", {{1}, {1, 0, 0, 0, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16}}},
  {"24", {{}, {1, 2, 3, 4, 5, 6, 7, 8, 9}}}};

TEST(Datagram, ReadsTheHeaderWithTheHighByteFirst)
{
  Datagram result;
  /* These bytes are written out: the rest of the tests trusts the writer of the bytes. */
  const Bytes bytes{
    'M',  'X',  'T',  'P',  '0',  '2',                                      /* pose */
    0x01, 0x02, 0x03, 0x04, 0x82, 0x01, 0x00, 0x01, 0x8D, 0x1E,             /* counter ... time */
    0x07, 23,   234,  1,    0,    0,    0x00, 0x20,                         /* person ... size */
    0x00, 0x00, 0x00, 0x05,                                                 /* segment 5 */
    0xC0, 0x50, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x3F, 0x80, 0x00, 0x00, /* -3.25, 2, 1 */
    0x3F, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
  ASSERT_TRUE(read(bytes, result));
  EXPECT_EQ(result.type, 2);
  EXPECT_EQ(result.counter, 0x01020304U);
  EXPECT_EQ(result.part, 2);
  EXPECT_TRUE(result.is_last);
  EXPECT_EQ(result.time_code, 101'662U);
  EXPECT_EQ(result.character, 7);
  ASSERT_EQ(result.items.size(), 1U);
  EXPECT_EQ(result.items[0].id, 5U);
  EXPECT_EQ(result.items[0].values[0], -3.25);
  EXPECT_EQ(result.items[0].values[1], 2.0);
  EXPECT_EQ(result.items[0].values[3], 1.0);
}

TEST(Datagram, ReadsEachTypeAndRefusesEveryOtherLength)
{
  for (const auto & [type, item] : kEachType) {
    Datagram result;
    Header header;
    header.type = type;
    const Bytes good = datagram(header, std::vector<ItemBytes>{item});
    ASSERT_TRUE(read(good, result)) << type;
    ASSERT_EQ(result.items.size(), 1U);
    for (std::size_t i = 0; i < item.values.size(); ++i) {
      EXPECT_EQ(result.items[0].values[i], item.values[i]);
    }
    for (std::size_t size = 0; size < good.size(); ++size) {
      EXPECT_FALSE(read(Bytes(good.begin(), good.begin() + static_cast<long>(size)), result))
        << type << " with " << size << " bytes";
      EXPECT_TRUE(result.items.empty());
    }
    Bytes longer = good;
    longer.push_back(0);
    EXPECT_FALSE(read(longer, result)) << type;
    Bytes more_items = good;
    more_items[11] = 2;
    EXPECT_FALSE(read(more_items, result)) << type;
  }
}

TEST(Datagram, OldVersionsSendOnlyThePositionOfTheCenterOfMass)
{
  Datagram result;
  Header header;
  header.type = "24";
  ASSERT_TRUE(read(datagram(header, std::vector<ItemBytes>{{{}, {0.1, 0.2, 0.9}}}), result));
  EXPECT_NEAR(result.items[0].values[2], 0.9, 1e-6);
  EXPECT_TRUE(std::isnan(result.items[0].values[3]));
}

TEST(Datagram, AnInfiniteNumberIsMissing)
{
  /* Recordings of MVN 2026.3 have speeds that are too large for a number of 32 bits. */
  Datagram result;
  Header header;
  header.type = "21";
  const double inf = std::numeric_limits<double>::infinity();
  ASSERT_TRUE(read(
    datagram(header, std::vector<ItemBytes>{{{2}, {0, 0, 1, 0, 0, inf, 0, 0, -inf}}}), result));
  EXPECT_EQ(result.items[0].values[2], 1.0);
  EXPECT_TRUE(std::isnan(result.items[0].values[5]));
  EXPECT_TRUE(std::isnan(result.items[0].values[8]));
}

TEST(Datagram, OldVersionsDoNotWriteTheSize)
{
  Datagram result;
  Bytes bytes = datagram(Header{}, std::vector<ItemBytes>{kEachType[0].second});
  bytes[22] = 0;
  bytes[23] = 0;
  EXPECT_TRUE(read(bytes, result));
}

TEST(Datagram, OtherTypesAreNotedAndOtherSendersRefused)
{
  Datagram result;
  Header header;
  header.type = "05";
  ASSERT_TRUE(read(datagram(header, Bytes{0, 0, 0, 12, '1', '2'}), result));
  EXPECT_EQ(result.type, 5);
  EXPECT_TRUE(result.items.empty());
  EXPECT_FALSE(read(Bytes(100, 0), result));
  EXPECT_FALSE(read({}, result));
  header.type = "x2";
  EXPECT_FALSE(read(datagram(header, Bytes(32, 0)), result));
}

TEST(Datagram, ASensorWithoutRawDataKeepsItsMagneticField)
{
  Datagram result;
  Header header;
  header.type = "23";
  const std::vector<ItemBytes> two{
    {{1}, {1, 0, 0, 0, 5, 6, 7, 0.25, 0.5, 0.75}}, {{9}, {1, 0, 0, 0, 5, 6, 7, 1, 2, 3}}};
  ASSERT_TRUE(read(datagram(header, two), result));
  ASSERT_EQ(result.items.size(), 2U);
  EXPECT_EQ(result.items[1].id, 9U);
  EXPECT_EQ(result.items[0].values[6], 7.0);
  for (std::size_t i = 7; i < 13; ++i) {
    EXPECT_TRUE(std::isnan(result.items[0].values[i])) << i;
  }
  EXPECT_EQ(result.items[0].values[13], 0.25);
  EXPECT_EQ(result.items[1].values[15], 3.0);
}

TEST(Datagram, TheTimeOfDayComesWithAndWithoutItsLength)
{
  Datagram result;
  Header header;
  header.type = "25";
  const std::string text = "12:14:21.324";
  const Bytes plain(text.begin(), text.end());
  Bytes with_length;
  addText(with_length, text);
  for (const Bytes & content : {plain, with_length}) {
    ASSERT_TRUE(read(datagram(header, content), result));
    ASSERT_EQ(result.items.size(), 1U);
    EXPECT_EQ(result.items[0].values[0], ((12 * 60 + 14) * 60 + 21) * 1000 + 324);
  }
  for (const std::string wrong : {"12:14:21:324", "1a:14:21.324", "12:14:21.32", ""}) {
    EXPECT_FALSE(read(datagram(header, Bytes(wrong.begin(), wrong.end())), result)) << wrong;
  }
}

/** @brief One point on a segment, in the bytes of the size of the body. */
void addPoint(Bytes & bytes, std::uint8_t segment, std::uint8_t number, double x)
{
  bytes.insert(bytes.end(), {0, segment, 0, number});
  addText(bytes, "pSpot");
  addWhole(bytes, 5);
  for (const double value : {x, 0.0, -0.5}) {
    addReal(bytes, value);
  }
}

TEST(Person, ComesInLines)
{
  Person person;
  const std::string first = "name:Ana: 2\nxmid:0020\ncolor:FF8000\nnew: thing\n";
  readPerson({first.begin(), first.end()}, person);
  EXPECT_EQ(person.name, "Ana: 2");
  EXPECT_EQ(person.suit, "0020");
  EXPECT_EQ(person.color, "FF8000");
  Bytes second;
  addText(second, "name:Eva\r\n"); /* with a length in front, and not every line */
  readPerson(second, person);
  EXPECT_EQ(person.name, "Eva");
  EXPECT_EQ(person.color, "FF8000");
  readPerson({}, person);
  EXPECT_EQ(person.name, "Eva");
}

TEST(Scale, ComesBitByBit)
{
  Bytes segments;
  addWhole(segments, 2);
  for (const char * name : {"Pelvis", "L5"}) {
    addText(segments, name);
    for (const double value : {0.0, 0.25, 1.0}) {
      addReal(segments, value);
    }
  }
  addWhole(segments, 0);
  Bytes points;
  addWhole(points, 0);
  addWhole(points, 2);
  addPoint(points, 1, 3, 0.5);
  addPoint(points, 2, 1, 0.75);
  Bytes again;
  addWhole(again, 0);
  addWhole(again, 1);
  addPoint(again, 1, 3, 1.5);

  BodyScale scale;
  EXPECT_TRUE(readScale(segments, scale));
  EXPECT_TRUE(readScale(points, scale));
  EXPECT_TRUE(readScale(again, scale));
  ASSERT_EQ(scale.segments.size(), 2U);
  EXPECT_EQ(scale.segments[1].name, "L5");
  EXPECT_EQ(scale.segments[1].origin, (Vector3{0.0, 0.25, 1.0}));
  ASSERT_EQ(scale.points.size(), 2U);
  EXPECT_EQ(scale.points[0].segment, 1);
  EXPECT_EQ(scale.points[0].number, 3);
  EXPECT_EQ(scale.points[0].name, "pSpot");
  EXPECT_EQ(scale.points[0].flags, 5U);
  EXPECT_EQ(scale.points[0].offset, (Vector3{1.5, 0.0, -0.5})) << "the newer one counts";

  /* Whatever is cut off or added: no crash, and what was known stays. */
  for (std::size_t size = 0; size < points.size(); ++size) {
    EXPECT_FALSE(readScale({points.begin(), points.begin() + long(size)}, scale)) << size;
  }
  Bytes endless;
  addWhole(endless, 1);
  addWhole(endless, std::numeric_limits<std::uint32_t>::max());
  EXPECT_FALSE(readScale(endless, scale));
  EXPECT_EQ(scale.points.size(), 2U);
}

}  // namespace
}  // namespace xsens_mvn_client
