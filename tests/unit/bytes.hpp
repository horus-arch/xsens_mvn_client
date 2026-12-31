/**
 * @file bytes.hpp
 * @brief Writes the bytes of a datagram, as the manual of Xsens describes them.
 */

#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "connection/datagram.hpp"

namespace xsens_mvn_client
{

/** @brief Adds a whole number of 32 bits. */
inline void addWhole(Bytes & bytes, std::uint32_t value)
{
  for (const unsigned shift : {24U, 16U, 8U, 0U}) {
    bytes.push_back(static_cast<std::uint8_t>(value >> shift));
  }
}

/** @brief Adds a number with decimals. */
inline void addReal(Bytes & bytes, double value)
{
  const auto number = static_cast<float>(value);
  std::uint32_t bits = 0;
  std::memcpy(&bits, &number, sizeof(bits));
  addWhole(bytes, bits);
}

/** @brief Adds a text with its length in front. */
inline void addText(Bytes & bytes, const std::string & text)
{
  addWhole(bytes, static_cast<std::uint32_t>(text.size()));
  bytes.insert(bytes.end(), text.begin(), text.end());
}

/** @brief The header of a datagram, with the usual values. */
struct Header
{
  std::string type{"02"}; /**< type of the datagram */
  std::uint32_t counter{1};
  std::uint8_t part{0x80};    /**< the only part */
  std::uint8_t items{0};      /**< number of items */
  std::uint32_t time_code{0}; /**< [ms] */
  std::uint8_t character{0};  /**< which person */
  std::uint8_t body{23};      /**< segments of the body */
  std::uint8_t props{0};      /**< often wrong in the stream of MVN, but for a pose */
  std::uint8_t fingers{0};    /**< the same */
};

/** @brief Puts a header in front of the items. */
inline Bytes datagram(const Header & header, const Bytes & items)
{
  Bytes bytes{'M', 'X', 'T', 'P'};
  bytes.insert(bytes.end(), header.type.begin(), header.type.end());
  addWhole(bytes, header.counter);
  bytes.push_back(header.part);
  bytes.push_back(header.items);
  addWhole(bytes, header.time_code);
  bytes.push_back(header.character);
  bytes.push_back(header.body);
  bytes.push_back(header.props);
  bytes.push_back(header.fingers);
  bytes.push_back(0);
  bytes.push_back(0);
  bytes.push_back(static_cast<std::uint8_t>(items.size() >> 8U));
  bytes.push_back(static_cast<std::uint8_t>(items.size()));
  bytes.insert(bytes.end(), items.begin(), items.end());
  return bytes;
}

/** @brief A datagram with these identifiers and values in each item. */
struct ItemBytes
{
  std::vector<std::uint32_t> ids; /**< segment, or the two points of a joint */
  std::vector<double> values;     /**< the values after them */
};

/** @brief Writes a whole datagram. */
inline Bytes datagram(Header header, const std::vector<ItemBytes> & items)
{
  Bytes bytes;
  for (const ItemBytes & item : items) {
    for (const std::uint32_t id : item.ids) {
      addWhole(bytes, id);
    }
    for (const double value : item.values) {
      addReal(bytes, value);
    }
  }
  header.items = static_cast<std::uint8_t>(items.size());
  return datagram(header, bytes);
}

/** @brief Writes a datagram of a type and a moment, with the usual header. */
inline Bytes datagram(
  const std::string & type, std::uint32_t counter, const std::vector<ItemBytes> & items)
{
  Header header;
  header.type = type;
  header.counter = counter;
  header.time_code = counter * 10;
  return datagram(header, items);
}

/** @brief The number of a point on a segment. */
inline std::uint32_t point(std::uint32_t segment, std::uint32_t number)
{
  return 256 * segment + number;
}

}  // namespace xsens_mvn_client
