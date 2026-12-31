/**
 * @file client.hpp
 * @brief Hears the network stream of Xsens MVN, for one person.
 *
 * Threads:
 *  - From connect() to disconnect() the client has one thread of its own. It reads the network and
 *    calls all your callbacks: return quickly from them.
 *  - Every function may be called from any thread. Only connect(), disconnect(), startStreaming(),
 *    stopStreaming() and the remote control are not possible inside a callback: they wait, so there
 *    they only return WRONG_THREAD.
 */

#pragma once

#include <functional>
#include <memory>
#include <string>

#include "xsens_mvn_client/types.hpp"

namespace xsens_mvn_client
{

/** @brief The connection to one MVN and one person. */
class Client
{
public:
  using SegmentsCallback = std::function<void(const Segments &)>;
  using JointAnglesCallback = std::function<void(const JointAngles &)>;
  using CenterOfMassCallback = std::function<void(const CenterOfMass &)>;
  using SensorsCallback = std::function<void(const Sensors &)>;
  using PointsCallback = std::function<void(const Points &)>;
  using TimeOfDayCallback = std::function<void(const TimeOfDay &)>;
  using ErrorCallback = std::function<void(const Error &)>;
  using WarningCallback = std::function<void(const std::string &)>;

  /** @brief Makes a client that is not connected. */
  Client();

  /** @brief Disconnects. Do not destroy a client inside one of its own callbacks. */
  ~Client();

  Client(const Client &) = delete;
  Client & operator=(const Client &) = delete;
  Client(Client &&) = delete;
  Client & operator=(Client &&) = delete;

  /* -- Callbacks: set them before connect() ------------------------------------------------------
   *
   * Each kind of data comes by itself, as soon as it is there: none waits for another. A kind with
   * a callback is wanted: connect() waits for it, and Settings::critical says what happens when it
   * stays away. */

  /**
   * @brief Sets who gets the segments.
   * @param callback Called once for each moment, after startStreaming().
   */
  void onSegments(SegmentsCallback callback);

  /**
   * @brief Sets who gets the joint angles.
   * @param callback Called once for each moment, after startStreaming().
   */
  void onJointAngles(JointAnglesCallback callback);

  /**
   * @brief Sets who gets the center of mass.
   * @param callback Called once for each moment, after startStreaming().
   */
  void onCenterOfMass(CenterOfMassCallback callback);

  /**
   * @brief Sets who gets what the sensors of the suit measure.
   * @param callback Called once for each moment, after startStreaming().
   */
  void onSensors(SensorsCallback callback);

  /**
   * @brief Sets who gets the points on the body.
   * @param callback Called once for each moment, after startStreaming().
   */
  void onPoints(PointsCallback callback);

  /**
   * @brief Sets who gets the time of day on the computer with MVN.
   * @param callback Called once for each moment, after startStreaming().
   */
  void onTimeOfDay(TimeOfDayCallback callback);

  /**
   * @brief Sets who hears about an error while the data comes: SILENT, PAUSED, NOT_STREAMED or
   * LINK_LOST. Only after LINK_LOST the connection has ended. The errors of a call do not come here.
   * @param callback Called once for each error.
   */
  void onError(ErrorCallback callback);

  /**
   * @brief Sets who hears what is special in the stream while the data goes on, as a second computer
   * that sends too. A kind that stays away is in report().
   * @param callback Called once for each warning.
   */
  void onWarning(WarningCallback callback);

  /* -- Connection ------------------------------------------------------------------------------ */

  /**
   * @brief Listens on the port, and waits until all that is wanted has come once.
   * @param settings All settings.
   * @return An error that says what to do, also what to switch on in MVN; or nothing. After an error
   * the port is free again.
   */
  [[nodiscard]] Error connect(const Settings & settings);

  /**
   * @brief Stops to listen. It is allowed at any time, also twice. It ends a connect() of another
   * thread.
   * @return WRONG_THREAD inside a callback, otherwise nothing.
   */
  Error disconnect();

  /**
   * @brief Says if there is a connection.
   * @return True from connect() until disconnect() or LINK_LOST, also while MVN is silent.
   */
  [[nodiscard]] bool isConnected() const;

  /* -- Data ------------------------------------------------------------------------------------ */

  /**
   * @brief Turns the callbacks of the data on.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error startStreaming();

  /**
   * @brief Turns the callbacks of the data off. MVN goes on sending. It waits for a callback that
   * is running: after it, no more data comes.
   * @return An error, or nothing.
   */
  [[nodiscard]] Error stopStreaming();

  /**
   * @brief Copies the last data of one kind, also of one without a callback, and also without
   * startStreaming().
   * @tparam Data Segments, JointAngles, CenterOfMass, Sensors, Points or TimeOfDay.
   * @param data Gets it.
   * @return False without a connection, or when none has come: then `data` is as before.
   */
  template <typename Data>
  [[nodiscard]] bool getLatest(Data & data) const;

  /* -- Remote control of MVN --------------------------------------------------------------------
   *
   * It must be switched on in the preferences of MVN. Each call waits for the answer, 2 s at most.
   * The data goes on. */

  /**
   * @brief Puts a marker into the recording that MVN makes now, at its present frame.
   * @param text The text of the marker; empty: the one that MVN has for it.
   * @return NOT_RECORDING, NO_ANSWER or another error, or nothing.
   */
  [[nodiscard]] Error addMarker(const std::string & text = "");

  /**
   * @brief Starts a recording in MVN. It needs a live session, with the suit.
   * @param name The name of its file, alone or with the whole path; empty: MVN chooses it.
   * @return REFUSED with the reason of MVN, NO_ANSWER or another error, or nothing.
   */
  [[nodiscard]] Error startRecording(const std::string & name = "");

  /**
   * @brief Ends the recording in MVN and saves it.
   * @return REFUSED, NO_ANSWER or another error, or nothing.
   */
  [[nodiscard]] Error stopRecording();

  /**
   * @brief Sends any command of the manual of the remote control, as `PlayPause` or `SessionInfo`.
   * @param command Its name in the manual, without `Req`.
   * @param attributes What goes with it.
   * @param answer Gets the attributes of the answer; most commands have none.
   * @return REFUSED, NO_ANSWER or another error, or nothing.
   */
  [[nodiscard]] Error ask(
    const std::string & command, const Attributes & attributes, Attributes & answer);

  /* -- State ----------------------------------------------------------------------------------- */

  /**
   * @brief Says how well the data comes. Call it regularly, for example each second: a callback that
   * failed is a warning only in the next report.
   * @return The report.
   */
  [[nodiscard]] Report report();

  /**
   * @brief Says what MVN streams, also after a connect() that failed.
   * @return What has come since connect().
   */
  [[nodiscard]] StreamInfo info() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_; /**< keeps the thread and the network out of this header */
};

}  // namespace xsens_mvn_client
