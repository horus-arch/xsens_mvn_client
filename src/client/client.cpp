/**
 * @file client.cpp
 * @brief The calls, the thread, the callbacks and the report.
 */

#include "xsens_mvn_client/client.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <mutex>
#include <optional>
#include <set>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>

#include "client/critical.hpp"
#include "connection/datagram.hpp"
#include "connection/remote_control.hpp"
#include "connection/stream.hpp"
#include "connection/udp_port.hpp"
#include "sensors/body.hpp"
#include "timing/mvn_clock.hpp"
#include "timing/rate_meter.hpp"

namespace xsens_mvn_client
{
namespace
{

using std::chrono::milliseconds;
using Seconds = std::chrono::duration<double>; /**< a time as a number */

constexpr milliseconds kLongestWait{100}; /**< longest wait for data: the thread looks around */
constexpr milliseconds kAllKinds{1000};   /**< all kinds come within this time after the first */
constexpr milliseconds kAnswer{1000};     /**< longest wait for one answer of the remote control */

/** @brief One of the kinds of data, in the order of Kind. */
using Data = std::variant<Segments, JointAngles, CenterOfMass, Sensors, Points, TimeOfDay>;

static_assert(std::variant_size_v<Data> == kKinds);

/** @brief What must be on in MVN for each kind. */
constexpr std::array<std::string_view, kKinds> kSwitches{
  "Linear Segment Kinematics and Angular Segment Kinematics",
  "Joint Angles",
  "Center of Mass",
  "Motion Tracker Kinematics",
  "Virtual Optical Marker Set",
  "Time Code"};

/**
 * @brief Writes a list for a person.
 * @param list The list until now, or nothing.
 * @param next What comes next in it.
 */
void append(std::string & list, std::string_view next)
{
  list += list.empty() ? "" : ", ";
  list += next;
}

/**
 * @brief Writes down a number that is new.
 * @param numbers The numbers until now, sorted.
 * @param number The number.
 */
void note(std::vector<int> & numbers, int number)
{
  const auto place = std::lower_bound(numbers.begin(), numbers.end(), number);
  if (place == numbers.end() || *place != number) {
    numbers.insert(place, number);
  }
}

/** @brief The error of a call without a connection. */
Error notConnected()
{
  return {ErrorCode::NOT_CONNECTED, "There is no connection to MVN."};
}

/** @brief The error of a call inside a callback. */
Error wrongThread()
{
  return {ErrorCode::WRONG_THREAD, "This is not possible inside a callback."};
}

/** @brief The error of a call that disconnect() has ended. */
Error cancelled()
{
  return {ErrorCode::CANCELLED, "disconnect() was called."};
}

}  // namespace

/** @brief All of the client. */
class Client::Impl
{
public:
  /** @brief Who hears what. */
  struct Callbacks
  {
    std::tuple<
      SegmentsCallback, JointAnglesCallback, CenterOfMassCallback, SensorsCallback, PointsCallback,
      TimeOfDayCallback>
      on_data;                  /**< one for each Kind, in that order */
    ErrorCallback on_error;     /**< see Client::onError() */
    WarningCallback on_warning; /**< see Client::onWarning() */
  };

  Impl() = default;
  ~Impl() { disconnect(); }
  Impl(const Impl &) = delete;
  Impl & operator=(const Impl &) = delete;
  Impl(Impl &&) = delete;
  Impl & operator=(Impl &&) = delete;

  /**
   * @brief Changes who gets a kind of data.
   * @param callback The new callback.
   */
  template <typename Callback>
  void setDataCallback(Callback callback)
  {
    const std::lock_guard lock(mutex_);
    std::get<Callback>(callbacks_.on_data) = std::move(callback);
  }

  /**
   * @brief Changes who hears about errors or warnings.
   * @param member Which one.
   * @param callback The new callback.
   */
  template <typename Callback>
  void setCallback(Callback Callbacks::*member, Callback callback)
  {
    const std::lock_guard lock(mutex_);
    callbacks_.*member = std::move(callback);
  }

  /* For the next functions see Client. */

  Error connect(const Settings & settings);
  Error disconnect();
  bool isConnected() const;
  Error setStreaming(bool is_on);
  template <typename One>
  bool getLatest(One & data) const;
  Error addMarker(const std::string & text);
  Error ask(const std::string & command, const Attributes & attributes, Attributes & answer);
  Report report();
  StreamInfo info() const;

private:
  /** @brief What the thread tells the callbacks. */
  struct Output
  {
    std::optional<Data> data;          /**< the last datagram has made it complete */
    std::vector<std::string> warnings; /**< for onWarning() */
    Error error;                       /**< for onError() */
  };

  /* -- Parts of connect() and disconnect(), in the thread of the caller -- */

  /**
   * @brief Forgets everything of the last connection.
   * @param settings The new settings.
   */
  void begin(const Settings & settings);

  /** @brief Ends the thread and closes the port, if there is something to end. */
  void end();

  /**
   * @brief Waits until all that is wanted is here.
   * @return An error, or nothing.
   */
  Error waitForData();

  /* -- The thread -- */

  /** @brief The thread: from the network to the callbacks. */
  void run();

  /**
   * @brief Looks at all that is new.
   * @param bytes A datagram; empty: none came.
   * @param lost The error of the network port, or nothing.
   * @param now The time.
   * @return What the callbacks must hear.
   */
  Output process(const Bytes & bytes, const Error & lost, Clock::time_point now);

  /**
   * @brief Takes one datagram.
   * @param bytes The datagram.
   * @param now When it arrived.
   * @param output Gets the data that it has made complete, and warnings.
   */
  void take(const Bytes & bytes, Clock::time_point now, Output & output);

  /**
   * @brief Checks if a datagram comes from the MVN that sent the others. Two at a time would mix
   * two persons.
   * @param now When it arrived.
   * @param output Gets a warning.
   * @return False when it is of another one.
   */
  bool isFromMvn(Clock::time_point now, Output & output);

  /**
   * @brief Makes the data of one moment.
   * @param kind Which kind.
   * @param datagrams All its datagrams.
   * @return The data, without its Moment.
   */
  Data convert(Kind kind, const Stream::Datagrams & datagrams);

  /**
   * @brief Looks which kinds are here, and if there is a new error.
   * @param lost The error of the network port, or nothing.
   * @param now The time.
   * @return The error, once; nothing while connect() runs, which returns it.
   */
  Error updateTrouble(const Error & lost, Clock::time_point now);

  /**
   * @brief Calls a callback. When it throws, that is only counted.
   * @param callback The callback; can be empty.
   * @param argument What it gets.
   */
  template <typename Argument>
  void call(const std::function<void(const Argument &)> & callback, const Argument & argument);

  /** @brief True in the thread of the callbacks. */
  bool isOwnThread() const { return std::this_thread::get_id() == thread_id_.load(); }

  /* -- What is here and what is not; mutex_ is held -- */

  /** @brief True when one of the kinds that are wanted comes; of all kinds when none is wanted. */
  bool isAnyHere() const;

  /**
   * @brief Lists the kinds that are wanted and do not come.
   * @param only_critical Leaves out those that are not critical.
   * @return What must be on in MVN, or nothing.
   */
  std::string missing(bool only_critical) const;

  /**
   * @brief Finds out if something critical does not come.
   * @return SILENT, PAUSED, NOT_STREAMED, or nothing.
   */
  Error findTrouble() const;

  /**
   * @brief Finds out why nothing is here.
   * @return The error.
   */
  Error explainSilence() const;

  std::mutex command_mutex_; /**< one connect() or disconnect() at a time */
  std::mutex remote_mutex_;  /**< one command of the remote control at a time */

  std::thread thread_;                     /**< the thread */
  std::atomic<std::thread::id> thread_id_; /**< its number while it runs */
  std::atomic<bool> is_ending_{false};     /**< it must end */

  /* Only for the thread, from its start on */
  UdpPort port_;                           /**< where MVN sends to */
  Callbacks active_;                       /**< the callbacks as they were at connect() */
  MvnClock clock_{Settings().time_source}; /**< gives each moment its time */
  Body body_;                              /**< names, axes and signs */
  Clock::time_point last_heard_;           /**< when MVN sent something */
  bool is_other_told_{false};              /**< a second computer sends, and onWarning() knows */
  std::set<DatagramType> segment_types_;   /**< what the segments are made of */

  std::mutex streaming_mutex_; /**< held while data is made and goes out: see stopStreaming() */
  bool is_streaming_{false};   /**< it is on */

  /* For all threads. No callback runs while this mutex is held. */
  mutable std::mutex mutex_;            /**< protects everything below */
  std::condition_variable changed_;     /**< new data, the end, or disconnect() */
  Callbacks callbacks_;                 /**< who hears what, from the next connect() on */
  Settings settings_;                   /**< they change only without the thread */
  int cancels_{0};                      /**< calls of disconnect() that wait */
  bool is_connected_{false};            /**< see isConnected() */
  std::array<Stream, kKinds> streams_;  /**< datagrams to moments, in the order of Kind */
  std::array<RateMeter, kKinds> rates_; /**< what arrives of each kind */
  std::array<RateMeter, kKinds> sent_;  /**< what MVN has sent of it, see Stream::sent() */
  std::array<Clock::time_point, kKinds> last_seen_{}; /**< arrival of the last of each kind */
  std::uint64_t repeated_{0};         /**< datagrams that MVN repeated since the last new */
  std::set<int> others_;              /**< persons that nobody wants, since the last new */
  Error trouble_;                     /**< the last error: see findTrouble(), or LINK_LOST */
  std::vector<std::string> warnings_; /**< for the next round of the thread */
  std::tuple<
    std::optional<Segments>, std::optional<JointAngles>, std::optional<CenterOfMass>,
    std::optional<Sensors>, std::optional<Points>, std::optional<TimeOfDay>>
    latest_;           /**< the last of each kind */
  Report report_;      /**< the numbers since connect() */
  Report last_report_; /**< the same at the last report() */
  StreamInfo info_;    /**< see info() */
};

/* -- Connection -------------------------------------------------------------------------------- */

Error Client::Impl::connect(const Settings & settings)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard command(command_mutex_);
  if (Error error = check(settings); error) {
    return error;
  }
  if (isConnected()) {
    return {ErrorCode::ALREADY_CONNECTED, "There is a connection already: disconnect first."};
  }
  end();
  begin(settings);

  std::vector<std::string> wanted;
  for (const StreamReport & stream : report_.streams) {
    if (stream.is_wanted) {
      wanted.emplace_back(stream.name);
    }
  }
  if (Error error = checkCritical(settings.critical, wanted); error) {
    return error;
  }
  Error error = port_.open(settings.address, settings.port);
  if (!error) {
    thread_ = std::thread([this] { run(); });
    error = waitForData();
  }
  if (error) {
    end();
  }
  return error;
}

Error Client::Impl::disconnect()
{
  if (isOwnThread()) {
    return wrongThread();
  }
  {
    const std::lock_guard lock(mutex_);
    ++cancels_;
  }
  changed_.notify_all();
  const std::lock_guard command(command_mutex_); /* waits for the connect() that it has ended */
  end();
  const std::lock_guard lock(mutex_);
  --cancels_;
  return {};
}

bool Client::Impl::isConnected() const
{
  const std::lock_guard lock(mutex_);
  return is_connected_;
}

void Client::Impl::begin(const Settings & settings)
{
  const std::lock_guard lock(mutex_);
  active_ = callbacks_;
  clock_ = MvnClock(settings.time_source);
  body_ = {};
  is_other_told_ = false;
  segment_types_.clear();

  settings_ = settings;
  streams_ = {};
  rates_ = {};
  sent_ = {};
  last_seen_ = {};
  repeated_ = 0;
  others_.clear();
  trouble_ = {};
  warnings_.clear();
  latest_ = {};
  info_ = {};
  report_ = {};
  for (std::size_t i = 0; i < kKinds; ++i) {
    StreamReport & stream = report_.streams.emplace_back();
    stream.kind = static_cast<Kind>(i);
    stream.name = kKindNames[i];
  }
  std::apply(
    [this](const auto &... callback) {
      std::size_t i = 0;
      ((report_.streams[i++].is_wanted = static_cast<bool>(callback)), ...);
    },
    active_.on_data);
}

void Client::Impl::end()
{
  {
    const std::lock_guard lock(mutex_);
    is_connected_ = false;
    trouble_ = {};
  }
  if (thread_.joinable()) {
    is_ending_ = true;
    thread_.join();
    is_ending_ = false;
  }
  port_.close();
  const std::lock_guard lock(streaming_mutex_);
  is_streaming_ = false;
}

Error Client::Impl::waitForData()
{
  std::unique_lock lock(mutex_);
  const Clock::time_point until = Clock::now() + settings_.connect_timeout;
  const auto is_over = [this] { return cancels_ > 0 || trouble_.code == ErrorCode::LINK_LOST; };
  const auto has_come = [](Clock::time_point seen) { return seen != Clock::time_point(); };
  changed_.wait_until(lock, until, [&] {
    return is_over() || std::any_of(last_seen_.begin(), last_seen_.end(), has_come);
  });
  /* All kinds come together: what is not here soon is not on in MVN. */
  changed_.wait_until(lock, std::min(until, Clock::now() + kAllKinds), [&] {
    return is_over() || (isAnyHere() && missing(false).empty());
  });
  if (cancels_ > 0) {
    return cancelled();
  }
  if (trouble_.code == ErrorCode::LINK_LOST) {
    return trouble_;
  }
  const std::string missing = this->missing(false);
  if (
    std::none_of(last_seen_.begin(), last_seen_.end(), has_come) ||
    (repeated_ > 0 && !missing.empty())) {
    return explainSilence();
  }
  if (!isAnyHere() || !this->missing(true).empty()) {
    return {
      ErrorCode::NOT_STREAMED,
      "MVN streams, but without: " + missing + ". Switch it on in the Network Streamer of MVN."};
  }
  is_connected_ = true;
  last_report_ = report_;
  return {};
}

/* -- The thread -------------------------------------------------------------------------------- */

void Client::Impl::run()
{
  thread_id_ = std::this_thread::get_id();
  Bytes bytes;
  Error lost;
  while (!is_ending_ && !lost) {
    lost = port_.read(bytes, Clock::now() + kLongestWait);
    Output output;
    {
      const std::lock_guard lock(streaming_mutex_); /* also for process(): see stopStreaming() */
      output = process(bytes, lost, Clock::now());
      for (const std::string & warning : output.warnings) {
        call(active_.on_warning, warning);
      }
      if (is_streaming_ && output.data) {
        std::visit(
          [this](const auto & data) {
            using One = std::decay_t<decltype(data)>;
            call(std::get<std::function<void(const One &)>>(active_.on_data), data);
          },
          *output.data);
      }
    }
    if (output.error) {
      call(active_.on_error, output.error);
    }
  }
  thread_id_ = std::thread::id();
}

Client::Impl::Output Client::Impl::process(
  const Bytes & bytes, const Error & lost, Clock::time_point now)
{
  Output output;
  const std::lock_guard lock(mutex_);
  output.warnings = std::exchange(warnings_, {});
  if (!bytes.empty()) {
    take(bytes, now, output);
  }
  output.error = updateTrouble(lost, now);
  changed_.notify_all();
  return output;
}

void Client::Impl::take(const Bytes & bytes, Clock::time_point now, Output & output)
{
  Datagram datagram;
  const bool is_good = read(bytes, datagram);
  if (datagram.type == 0) {
    ++report_.unreadable;
    return;
  }
  if (!isFromMvn(now, output)) {
    return;
  }
  note(info_.characters, datagram.character);
  if (datagram.character != settings_.character) {
    others_.insert(datagram.character);
    return;
  }
  note(info_.types, datagram.type);
  const bool is_scale = static_cast<DatagramType>(datagram.type) == DatagramType::SCALE;
  if (!is_good || (is_scale && !readScale(datagram.content, info_.scale))) {
    ++report_.unreadable;
    return;
  }
  if (static_cast<DatagramType>(datagram.type) == DatagramType::PERSON) {
    readPerson(datagram.content, info_.person);
  }
  const std::optional<Kind> kind = kindOf(datagram.type);
  if (!kind) {
    return;
  }

  const auto i = static_cast<std::size_t>(*kind);
  Stream & stream = streams_[i];
  const Clock::time_point time = clock_.stamp(datagram.counter, datagram.time_code, now);
  const std::uint64_t repeated = stream.repeated();
  const std::uint64_t sent = stream.sent();
  const std::optional<Stream::Datagrams> datagrams = stream.add(std::move(datagram));
  repeated_ += stream.repeated() - repeated;
  if (!datagrams) {
    return;
  }
  report_.streams[i].received = stream.received();
  rates_[i].add(now, 1);
  sent_[i].add(now, stream.sent() - sent);
  last_seen_[i] = now;
  repeated_ = 0;
  others_.clear();
  output.data = convert(*kind, *datagrams);
  std::visit(
    [this, time](auto & data) {
      data.time = time;
      std::get<std::optional<std::decay_t<decltype(data)>>>(latest_) = data;
    },
    *output.data);

  if (*kind == Kind::SEGMENTS && segment_types_ != stream.types()) {
    const bool is_first = segment_types_.empty();
    segment_types_ = stream.types();
    std::string names;
    for (const DatagramType type : segment_types_) {
      append(names, nameInMvn(type));
    }
    if (!is_first) {
      output.warnings.push_back(
        "MVN has changed what it sends of the segments, now: " + names + ".");
    }
  }
}

bool Client::Impl::isFromMvn(Clock::time_point now, Output & output)
{
  if (
    !info_.sender.empty() && info_.sender != port_.sender() &&
    now - last_heard_ < settings_.lost_timeout) {
    if (!std::exchange(is_other_told_, true)) {
      output.warnings.push_back(
        "A second computer sends to this port, it is left out: " + port_.sender() + ".");
    }
    return false;
  }
  info_.sender = port_.sender();
  last_heard_ = now;
  return true;
}

Data Client::Impl::convert(Kind kind, const Stream::Datagrams & datagrams)
{
  switch (kind) {
    case Kind::SEGMENTS:
      return body_.segments(datagrams);
    case Kind::JOINT_ANGLES:
      return Body::jointAngles(datagrams);
    case Kind::CENTER_OF_MASS:
      return Body::centerOfMass(datagrams);
    case Kind::SENSORS:
      return Body::sensors(datagrams, settings_.magnetic_unit);
    case Kind::POINTS:
      return Body::points(datagrams);
    case Kind::TIME_OF_DAY:
      break;
  }
  return Body::timeOfDay(datagrams);
}

Error Client::Impl::updateTrouble(const Error & lost, Clock::time_point now)
{
  for (std::size_t i = 0; i < kKinds; ++i) {
    const bool has_come = last_seen_[i] != Clock::time_point();
    report_.streams[i].is_here = has_come && now - last_seen_[i] < settings_.lost_timeout;
  }
  const ErrorCode before = trouble_.code;
  if (lost) {
    trouble_ = lost;
  } else {
    trouble_ = is_connected_ ? findTrouble() : Error{};
  }
  const bool is_new = is_connected_ && trouble_.code != before;
  is_connected_ = is_connected_ && !lost;
  return is_new ? trouble_ : Error{};
}

template <typename Argument>
void Client::Impl::call(
  const std::function<void(const Argument &)> & callback, const Argument & argument)
{
  if (!callback) {
    return;
  }
  std::string reason;
  try {
    callback(argument);
    return;
  } catch (const std::exception & error) {
    reason = error.what();
  } catch (...) {
    reason = "not a std::exception";
  }
  const std::lock_guard lock(mutex_);
  ++report_.callback_errors;
  report_.callback_error = reason;
}

/* -- What is here and what is not -------------------------------------------------------------- */

bool Client::Impl::isAnyHere() const
{
  const bool is_any_wanted = std::any_of(
    report_.streams.begin(), report_.streams.end(),
    [](const StreamReport & stream) { return stream.is_wanted; });
  return std::any_of(
    report_.streams.begin(), report_.streams.end(), [is_any_wanted](const StreamReport & stream) {
      return stream.is_here && (stream.is_wanted || !is_any_wanted);
    });
}

std::string Client::Impl::missing(bool only_critical) const
{
  std::string names;
  for (std::size_t i = 0; i < kKinds; ++i) {
    const StreamReport & stream = report_.streams[i];
    if (
      stream.is_wanted && !stream.is_here &&
      (!only_critical || isCritical(settings_.critical, std::string(stream.name)))) {
      append(names, kSwitches[i]);
    }
  }
  return names;
}

Error Client::Impl::findTrouble() const
{
  if (!isAnyHere()) {
    return explainSilence();
  }
  const std::string names = missing(true);
  return names.empty() ? Error{}
                       : Error{ErrorCode::SILENT, "MVN does not send any more: " + names + "."};
}

Error Client::Impl::explainSilence() const
{
  const std::string port = "port " + std::to_string(settings_.port);
  if (repeated_ > 0) {
    return {ErrorCode::PAUSED, "MVN is paused: it sends the same moment again and again."};
  }
  if (!others_.empty()) {
    std::string others;
    for (const int character : others_) {
      append(others, std::to_string(character));
    }
    return {
      ErrorCode::NOT_STREAMED, "MVN streams the character " + others + ", but not " +
                                 std::to_string(settings_.character) + ", which is wanted."};
  }
  if (is_connected_) {
    return {ErrorCode::SILENT, "MVN is silent: nothing new arrives on " + port + "."};
  }
  if (!info_.types.empty()) {
    return {
      ErrorCode::NOT_STREAMED, "MVN streams, but without: " + missing(false) +
                                 ". Switch it on in the Network Streamer of MVN."};
  }
  if (report_.unreadable > 0) {
    return {ErrorCode::WRONG_DATA, "Something arrives on " + port + ", but it is not from MVN."};
  }
  return {
    ErrorCode::NOTHING_ARRIVES,
    "Nothing arrives on " + port +
      ". Is the Network Streamer of MVN on, with the address of this computer and this port? Does "
      "a firewall block it?"};
}

/* -- Data and state ---------------------------------------------------------------------------- */

Error Client::Impl::setStreaming(bool is_on)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard lock(streaming_mutex_);
  if (!isConnected()) {
    return notConnected();
  }
  is_streaming_ = is_on;
  return {};
}

template <typename One>
bool Client::Impl::getLatest(One & data) const
{
  const std::lock_guard lock(mutex_);
  const auto & latest = std::get<std::optional<One>>(latest_);
  if (!is_connected_ || !latest) {
    return false;
  }
  data = *latest;
  return true;
}

Error Client::Impl::ask(
  const std::string & command, const Attributes & attributes, Attributes & answer)
{
  if (isOwnThread()) {
    return wrongThread();
  }
  const std::lock_guard remote(remote_mutex_);
  std::string address;
  int port = 0;
  {
    const std::lock_guard lock(mutex_);
    if (!is_connected_) {
      return notConnected();
    }
    address = settings_.remote_address.empty() ? info_.sender : settings_.remote_address;
    port = settings_.remote_port;
  }
  return RemoteControl(address, port).ask(command, attributes, answer, kAnswer);
}

Error Client::Impl::addMarker(const std::string & text)
{
  /* The manual says that nobody knows what a marker does when MVN plays a file: ask first. */
  Attributes answer;
  if (Error error = ask("SessionStatus", {}, answer); error) {
    return error;
  }
  if (answer["isRecording"] != "TRUE") {
    return {ErrorCode::NOT_RECORDING, "MVN does not record: a marker needs a recording."};
  }
  return ask("AddMarker", text.empty() ? Attributes{} : Attributes{{"Text", text}}, answer);
}

Report Client::Impl::report()
{
  const std::lock_guard lock(mutex_);
  Report report = report_;
  if (!is_connected_) {
    for (StreamReport & stream : report.streams) {
      stream.is_here = false;
    }
    report.message = trouble_ ? trouble_.message : notConnected().message;
    return report;
  }
  const Clock::time_point now = Clock::now();
  for (std::size_t i = 0; i < kKinds; ++i) {
    StreamReport & stream = report.streams[i];
    stream.rate = rates_[i].rate(now);
    stream.arrived = std::min(stream.rate / sent_[i].rate(now), 1.0);
    if (stream.received > 0) {
      stream.age = Seconds(now - last_seen_[i]).count();
    }
    if (stream.is_wanted && stream.is_here) {
      report.rate = std::fmin(report.rate, stream.rate); /* NaN does not count */
    }
  }
  const Report before = std::exchange(last_report_, report_);
  if (trouble_) {
    report.message = trouble_.message;
    return report;
  }

  if (const std::string names = missing(false); !names.empty()) {
    report.warning = "MVN does not send: " + names + ".";
  }
  const auto warn = [&report](const std::string & text) {
    report.warning += (report.warning.empty() ? "" : " ") + text;
  };
  if (report.unreadable > before.unreadable) {
    warn("Something arrives that cannot be read.");
  }
  if (report.callback_errors > before.callback_errors) {
    warn("A callback failed: " + report.callback_error + ".");
  }
  report.health = report.warning.empty() ? Health::GOOD : Health::WARNING;
  report.message = std::isnan(report.rate)
                     ? "The data comes."
                     : std::to_string(std::lround(report.rate)) + " samples per second.";
  report.message += (report.warning.empty() ? "" : " ") + report.warning;
  return report;
}

StreamInfo Client::Impl::info() const
{
  const std::lock_guard lock(mutex_);
  return info_;
}

/* -- Client: every call goes to its Impl ------------------------------------------------------- */

Client::Client() : impl_(std::make_unique<Impl>())
{
}

Client::~Client() = default;

void Client::onSegments(SegmentsCallback callback)
{
  impl_->setDataCallback(std::move(callback));
}

void Client::onJointAngles(JointAnglesCallback callback)
{
  impl_->setDataCallback(std::move(callback));
}

void Client::onCenterOfMass(CenterOfMassCallback callback)
{
  impl_->setDataCallback(std::move(callback));
}

void Client::onSensors(SensorsCallback callback)
{
  impl_->setDataCallback(std::move(callback));
}

void Client::onPoints(PointsCallback callback)
{
  impl_->setDataCallback(std::move(callback));
}

void Client::onTimeOfDay(TimeOfDayCallback callback)
{
  impl_->setDataCallback(std::move(callback));
}

void Client::onError(ErrorCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_error, std::move(callback));
}

void Client::onWarning(WarningCallback callback)
{
  impl_->setCallback(&Impl::Callbacks::on_warning, std::move(callback));
}

Error Client::connect(const Settings & settings)
{
  return impl_->connect(settings);
}

Error Client::disconnect()
{
  return impl_->disconnect();
}

bool Client::isConnected() const
{
  return impl_->isConnected();
}

Error Client::startStreaming()
{
  return impl_->setStreaming(true);
}

Error Client::stopStreaming()
{
  return impl_->setStreaming(false);
}

/** @cond the pages show the declaration in client.hpp */
template <typename One>
bool Client::getLatest(One & data) const
{
  return impl_->getLatest(data);
}

template bool Client::getLatest(Segments & data) const;
template bool Client::getLatest(JointAngles & data) const;
template bool Client::getLatest(CenterOfMass & data) const;
template bool Client::getLatest(Sensors & data) const;
template bool Client::getLatest(Points & data) const;
template bool Client::getLatest(TimeOfDay & data) const;
/** @endcond */

Error Client::addMarker(const std::string & text)
{
  return impl_->addMarker(text);
}

Error Client::startRecording(const std::string & name)
{
  Attributes answer;
  return impl_->ask(
    "StartRecording", name.empty() ? Attributes{} : Attributes{{"SessionName", name}}, answer);
}

Error Client::stopRecording()
{
  Attributes answer;
  return impl_->ask("StopRecording", {}, answer);
}

Error Client::ask(const std::string & command, const Attributes & attributes, Attributes & answer)
{
  return impl_->ask(command, attributes, answer);
}

Report Client::report()
{
  return impl_->report();
}

StreamInfo Client::info() const
{
  return impl_->info();
}

}  // namespace xsens_mvn_client
