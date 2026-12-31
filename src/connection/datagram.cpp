/**
 * @file datagram.cpp
 * @brief From the bytes of MVN to numbers: the only file that knows its protocol.
 */

#include "connection/datagram.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace xsens_mvn_client
{
namespace
{

constexpr std::string_view kMagic = "MXTP"; /**< begin of each datagram */
constexpr std::uint32_t kLastPart = 0x80;   /**< marks the last part */
constexpr std::size_t kNumberSize = 4;      /**< bytes of one number */

constexpr std::size_t kShortSensor = 11; /**< numbers of a sensor in the manual */
constexpr std::size_t kFieldInShort = 7; /**< the magnetic field in it, among the values */
constexpr std::size_t kFieldInLong = 13; /**< the same with acceleration and angular velocity */

/** @brief What one item has. */
struct Layout
{
  std::size_t ids{0};    /**< identifiers */
  std::size_t values{0}; /**< values after them */
};

/** @brief Takes one number after the other. After the end of the bytes it gives 0. */
class Reader
{
public:
  /**
   * @brief Starts at the first byte.
   * @param bytes The bytes; they must stay.
   */
  explicit Reader(const Bytes & bytes) : bytes_(&bytes) {}

  /**
   * @brief Takes a whole number.
   * @param size Its bytes, up to 4.
   * @return The number.
   */
  std::uint32_t whole(std::size_t size = kNumberSize)
  {
    std::uint32_t result = 0;
    for (std::size_t i = 0; has(size - i) && i < size; ++i) {
      result = (result << 8U) | (*bytes_)[at_++];
    }
    return result;
  }

  /**
   * @brief Takes a number with decimals.
   * @return The number; NaN also for an infinite one: MVN 2026 sends some.
   */
  double real()
  {
    static_assert(sizeof(float) == kNumberSize && std::numeric_limits<float>::is_iec559);
    const std::uint32_t bits = whole();
    float number = 0.0F;
    std::memcpy(&number, &bits, sizeof(number));
    return std::isfinite(number) ? number : kNaN;
  }

  /**
   * @brief Takes three numbers with decimals.
   * @return The numbers.
   */
  Vector3 vector() { return {real(), real(), real()}; }

  /**
   * @brief Takes a text.
   * @param size Its bytes.
   * @return The text.
   */
  std::string text(std::size_t size)
  {
    if (!has(size)) {
      return {};
    }
    const auto begin = bytes_->begin() + static_cast<std::ptrdiff_t>(at_);
    at_ += size;
    return {begin, begin + static_cast<std::ptrdiff_t>(size)};
  }

  /**
   * @brief Counts what is left.
   * @return The number of bytes.
   */
  [[nodiscard]] std::size_t left() const { return bytes_->size() - at_; }

  /**
   * @brief Checks that there were never too few bytes.
   * @return True while all is well.
   */
  [[nodiscard]] bool isGood() const { return is_good_; }

private:
  /**
   * @brief Checks if there are so many bytes. When not, nothing is good any more.
   * @param size The number of bytes.
   * @return True when there are.
   */
  bool has(std::size_t size)
  {
    is_good_ = is_good_ && size <= left();
    return is_good_;
  }

  const Bytes * bytes_; /**< the bytes */
  std::size_t at_{0};   /**< the next one */
  bool is_good_{true};  /**< there were always enough */
};

/**
 * @brief Finds what the items of a datagram have.
 * @param type Type of the datagram.
 * @param size Bytes of all its items.
 * @param count Number of its items.
 * @return The layout, or nothing for a type without items, or one that is not read.
 */
std::optional<Layout> layoutOf(int type, std::size_t size, std::size_t count)
{
  switch (static_cast<DatagramType>(type)) {
    case DatagramType::POSE:
      return Layout{1, 7};
    case DatagramType::POINTS:
      return Layout{1, 3};
    case DatagramType::JOINT_ANGLES:
      return Layout{2, 3};
    case DatagramType::LINEAR:
      return Layout{1, 9};
    case DatagramType::ANGULAR:
      return Layout{1, 10};
    case DatagramType::SENSORS:
      return size == count * kShortSensor * kNumberSize ? Layout{1, 10} : Layout{1, 16};
    case DatagramType::CENTER_OF_MASS: /* old versions send only the position */
      return size == 3 * kNumberSize ? Layout{0, 3} : Layout{0, 9};
    case DatagramType::PERSON:
    case DatagramType::SCALE:
    case DatagramType::TIME_OF_DAY:
      break;
  }
  return std::nullopt;
}

/**
 * @brief Reads all items.
 * @param reader Stands at the first one.
 * @param layout What each of them has.
 * @param items Gets them; it has their number.
 */
void readItems(Reader & reader, const Layout & layout, std::vector<Item> & items)
{
  for (Item & item : items) {
    item.values.fill(kNaN);
    item.id = layout.ids > 0 ? reader.whole() : 0;
    item.child = layout.ids > 1 ? reader.whole() : 0;
    std::generate_n(item.values.begin(), layout.values, [&reader] { return reader.real(); });
  }
}

/**
 * @brief Reads the time of day.
 * @param reader Stands at its first byte.
 * @return Time since midnight [ms], or nothing when it is written in another way.
 */
std::optional<double> readTimeOfDay(Reader & reader)
{
  constexpr std::string_view kForm = "00:00:00.000";
  if (reader.left() == kForm.size() + kNumberSize) {
    reader.whole(); /* the length */
  }
  if (reader.left() != kForm.size()) {
    return std::nullopt;
  }
  const std::string text = reader.text(kForm.size());
  std::array<int, 4> parts{}; /* hours, minutes, seconds, milliseconds */
  std::size_t part = 0;
  for (std::size_t i = 0; i < text.size(); ++i) {
    if (kForm[i] != '0') {
      if (text[i] != kForm[i]) {
        return std::nullopt;
      }
      ++part;
    } else if (text[i] < '0' || text[i] > '9') {
      return std::nullopt;
    } else {
      parts[part] = 10 * parts[part] + (text[i] - '0');
    }
  }
  return ((parts[0] * 60.0 + parts[1]) * 60.0 + parts[2]) * 1000.0 + parts[3];
}

/**
 * @brief Takes the spaces off both ends of a text.
 * @param text The text.
 * @return The text without them.
 */
std::string trimmed(const std::string & text)
{
  constexpr const char * kSpaces = " \t\r";
  const std::size_t first = text.find_first_not_of(kSpaces);
  return first == std::string::npos
           ? std::string()
           : text.substr(first, text.find_last_not_of(kSpaces) - first + 1);
}

}  // namespace

bool read(const Bytes & bytes, Datagram & datagram)
{
  datagram = {};
  Reader reader(bytes);
  if (reader.text(kMagic.size()) != kMagic) {
    return false;
  }
  const std::string digits = reader.text(2);
  if (digits.size() != 2 || digits.find_first_not_of("0123456789") != std::string::npos) {
    return false;
  }
  datagram.counter = reader.whole();
  const std::uint32_t part = reader.whole(1);
  datagram.part = static_cast<std::uint8_t>(part % kLastPart);
  datagram.is_last = part >= kLastPart;
  const std::size_t count = reader.whole(1);
  datagram.time_code = reader.whole();
  datagram.character = static_cast<int>(reader.whole(1));
  datagram.body = reader.whole(1);
  datagram.props = reader.whole(1);
  datagram.fingers = reader.whole(1);
  reader.whole(2);
  const std::size_t told = reader.whole(2);
  if (!reader.isGood()) {
    return false;
  }
  datagram.type = std::stoi(digits);
  if (told != 0 && told != reader.left()) {
    return false;
  }

  const auto type = static_cast<DatagramType>(datagram.type);
  if (type == DatagramType::PERSON || type == DatagramType::SCALE) {
    datagram.content.assign(bytes.end() - static_cast<std::ptrdiff_t>(reader.left()), bytes.end());
    return true;
  }
  if (type == DatagramType::TIME_OF_DAY) {
    const std::optional<double> time = readTimeOfDay(reader);
    if (time) {
      datagram.items.emplace_back().values.fill(kNaN);
      datagram.items.back().values[0] = *time;
    }
    return time.has_value();
  }
  const std::optional<Layout> layout = layoutOf(datagram.type, reader.left(), count);
  if (!layout) {
    return true;
  }
  if (reader.left() != count * (layout->ids + layout->values) * kNumberSize) {
    return false;
  }
  datagram.items.resize(count);
  readItems(reader, *layout, datagram.items);
  if (type == DatagramType::SENSORS && layout->values <= kFieldInLong) {
    for (Item & item : datagram.items) { /* the magnetic field to its place in the long one */
      auto * const field = item.values.begin() + kFieldInShort;
      std::copy_n(field, 3, item.values.begin() + kFieldInLong);
      std::fill_n(field, 3, kNaN);
    }
  }
  return true;
}

void readPerson(const Bytes & content, Person & person)
{
  Reader reader(content);
  /* The time of day has a length in front that is not in the manual: perhaps this text too. */
  if (Reader(content).whole() + kNumberSize == content.size()) {
    reader.whole();
  }
  const std::string text = reader.text(reader.left());
  for (std::size_t begin = 0; begin < text.size();) {
    const std::size_t end = std::min(text.find('\n', begin), text.size());
    const std::string line = text.substr(begin, end - begin);
    begin = end + 1;
    const std::size_t colon = line.find(':');
    if (colon == std::string::npos) {
      continue;
    }
    const std::string what = trimmed(line.substr(0, colon));
    const std::string value = trimmed(line.substr(colon + 1));
    if (what == "name") {
      person.name = value;
    } else if (what == "xmid") {
      person.suit = value;
    } else if (what == "color") {
      person.color = value;
    }
  }
}

bool readScale(const Bytes & content, BodyScale & scale)
{
  Reader reader(content);
  std::vector<ScaleSegment> segments;
  for (std::uint32_t left = reader.whole(); left > 0 && reader.isGood(); --left) {
    ScaleSegment & segment = segments.emplace_back();
    segment.name = reader.text(reader.whole());
    segment.origin = reader.vector();
  }
  std::vector<ScalePoint> points;
  for (std::uint32_t left = reader.whole(); left > 0 && reader.isGood(); --left) {
    ScalePoint & point = points.emplace_back();
    point.segment = static_cast<int>(reader.whole(2));
    point.number = static_cast<int>(reader.whole(2));
    point.name = reader.text(reader.whole());
    point.flags = reader.whole();
    point.offset = reader.vector();
  }
  if (!reader.isGood() || reader.left() > 0) {
    return false;
  }

  if (!segments.empty()) {
    scale.segments = std::move(segments);
  }
  for (ScalePoint & point : points) {
    const auto known =
      std::find_if(scale.points.begin(), scale.points.end(), [&point](const ScalePoint & other) {
        return other.segment == point.segment && other.number == point.number;
      });
    if (known == scale.points.end()) {
      scale.points.push_back(std::move(point));
    } else {
      *known = std::move(point);
    }
  }
  return true;
}

}  // namespace xsens_mvn_client
