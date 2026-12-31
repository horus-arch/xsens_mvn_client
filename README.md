# xsens_mvn_client

[![Build](https://github.com/horus-arch/xsens_mvn_client/actions/workflows/build.yml/badge.svg)](https://github.com/horus-arch/xsens_mvn_client/actions/workflows/build.yml)
[![Test](https://github.com/horus-arch/xsens_mvn_client/actions/workflows/test.yml/badge.svg)](https://github.com/horus-arch/xsens_mvn_client/actions/workflows/test.yml)
[![Lint](https://github.com/horus-arch/xsens_mvn_client/actions/workflows/lint.yml/badge.svg)](https://github.com/horus-arch/xsens_mvn_client/actions/workflows/lint.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

C++ library for the **Xsens motion capture suit**, through the network stream of its software MVN.

<p align="center">
  <img src="docs/images/mvn_suit.png" width="420" alt="The case with the sensors of the suit">
</p>

## Features

- Pose, velocity and acceleration of the 23 body segments
- Three angles for each of the 22 joints
- Center of mass
- Sensors of the suit: acceleration, angular velocity, magnetic field and orientation
- Fingers, props, ergonomic angles and points on the body
- Name and body size of the person
- Markers, and start and stop of a recording in MVN
- Live suit or playback
- Time of the measurement or of the arrival
- Critical and optional kinds of data
- Rate report

## Architecture

MVN calculates the body on a Windows computer, and sends each kind of data by itself. The thread of this library reads the network, gives the values their names, axes and times, and calls your callbacks. No kind waits for another. All that belongs to one moment has the same time.

The data can come to you, or you ask for it: each callback of the data has its `getLatest`, which copies the newest value and never waits. That is for a loop with its own rate, as a controller. A callback gets every value, `getLatest` only the last one.

```mermaid
flowchart LR
    subgraph caller["Caller thread"]
        direction TB
        connection["<b>Connection</b><br/>connect · disconnect<br/>startStreaming · stopStreaming"]
        remote["<b>Remote control</b><br/>addMarker<br/>startRecording · stopRecording"]
    end

    mvn(("MVN<br/>on Windows"))

    subgraph library["Library thread"]
        direction TB
        port["UdpPort<br/>the network"]
        datagram["Datagram<br/>bytes to numbers"]
        client["Client<br/>time · rate · losses"]
        stream["Stream, one for each kind<br/>whole moments"]
        body["Body<br/>names · axes · signs"]
        port --> datagram --> client --> stream --> body
    end

    subgraph callbacks["Callbacks"]
        direction TB
        error["onError<br/>onWarning"]
        data["onSegments<br/>onJointAngles<br/>onCenterOfMass<br/>onSensors<br/>onPoints<br/>onTimeOfDay"]
    end

    connection --> port
    remote <-->|"command, answer"| mvn
    mvn -->|"UDP"| port
    client -->|"silent or lost"| error
    body --> data
```

## The folder

| Folder | What goes in |
|---|---|
| `include/xsens_mvn_client/` | the headers for whoever uses the library |
| `src/` | the code, in groups: `client`, `connection`, `sensors` and `timing` |
| `examples/` | a small program that prints the data |
| `tests/` | the tests, without and with MVN |
| `docs/` | the pictures, and the settings for the pages of the code |
| `cmake/` | warnings, sanitizers |

## Requirements

Ubuntu 24.04, and a computer with MVN in the same network.

| What | Version | For |
|---|---|---|
| Asio (`libasio-dev`) | 1.28 | the network |
| CMake | 3.16 | building |
| C++ compiler | C++17 | building |
| GTest | any | the tests |
| Doxygen, Graphviz | any | the documentation, optional |

## Build

```bash
make build
```

This builds the library, the example and the tests. `make` alone shows all commands. `colcon build` works too, and leaves the tests out. All options are explained at the top of [CMakeLists.txt](CMakeLists.txt). Another CMake project uses the library with `find_package(xsens_mvn_client REQUIRED)` and the target `xsens_mvn_client::xsens_mvn_client`.

## Usage

1. Put both computers in the same network. MVN connects to this one, so its own address is not needed anywhere.
2. In MVN, open **Options > Network Streamer**. Add this computer with its address (`hostname -I` shows it), port 9763 and the protocol UDP, and tick the row. The [manual of MVN](https://www.xsens.com/hubfs/Downloads/Manuals/MVN_User_Manual.pdf) and a [video of Xsens](https://www.xsens.com/tutorials?video=setting-up-multiple-streams) show it. Without its licence, MVN has no Network Streamer.
3. Switch on what you want there:

| In the Network Streamer | What you get |
|---|---|
| Linear Segment Kinematics and Angular Segment Kinematics | `onSegments` |
| Joint Angles | `onJointAngles`, with the ergonomic angles |
| Center of Mass | `onCenterOfMass` |
| Motion Tracker Kinematics | `onSensors` |
| Position + Orientation (Quaternion) | fingers and props, in `onSegments` |
| Virtual Optical Marker Set | `onPoints` |
| Time Code | `onTimeOfDay` |

4. Wear the suit, or play a recording in a loop. MVN streams both.
5. Print the data, until Ctrl-C:

```bash
./build/xsens_mvn_monitor
```

With another port than 9763, write it behind: `./build/xsens_mvn_monitor 9764`.

For your own program, start from [examples/xsens_mvn_monitor.cpp](examples/xsens_mvn_monitor.cpp). Every call is explained in [client.hpp](include/xsens_mvn_client/client.hpp), every setting and every value in [types.hpp](include/xsens_mvn_client/types.hpp).

> [!IMPORTANT]
> - **A kind of data with a callback is wanted:** `connect` waits for it, and says what to switch on in MVN when it does not come.
> - **The suit is calibrated in MVN.** No program can start that.
> - **You say what must come,** with `critical`: `all`, `none`, or some of the wanted ones: `segments`, `joint_angles`, `center_of_mass`, `sensors`, `points` and `time_of_day`. Without it `connect` fails, and losing it later is an error. The rest is only a warning in `report()`.
> - **A pause of MVN is a loss too:** without any data for `lost_timeout` it is an error. The library goes on listening, and the data comes back by itself.
> - **With one sensor of the suit off, MVN stops the data of the whole suit,** and does not say which sensor it is. When the sensor is on again, the data comes back.
> - **The time is the one of the measurement,** from the clock of MVN and the arrivals. The delay inside MVN is not known, and is not in it. With `time_source` set to `ARRIVAL` it is when the data arrived.
> - **Keep only one window open in MVN.** With a recording open beside the live window it leaves out many frames. `report()` shows how much arrives.
> - **Several persons:** add this computer in MVN once for each person, with another port, and use one client for each, with its `port` and `character`.

### Rates

The highest rate depends on the suit and on what the person wears:

| Suit configuration in MVN | Sensors | Xsens Awinda | Xsens Link |
|---|---|---|---|
| Full Body | 17 | 60 Hz | 240 Hz |
| Full Body no hands | 15 | 60 Hz | 240 Hz |
| Upper Body | 11 | 60 Hz | 240 Hz |
| Upper Body no hands | 9 | 100 Hz | 240 Hz |
| Lower Body with Sternum | 8 | 100 Hz | 240 Hz |
| Lower Body | 7 | 100 Hz | 240 Hz |

The rate is chosen in MVN, not here. The numbers are from the [manual of MVN](https://www.xsens.com/hubfs/Downloads/Manuals/MVN_User_Manual.pdf). `report()` shows the rate that really arrives.

### Axes and units

| Value | Unit | Axes |
|---|---|---|
| Position, velocity, acceleration | m, m/s, m/s² | fixed frame of MVN, z up |
| Orientation of a segment | quaternion w, x, y, z | standing with the arms down: x front, y left, z up |
| Angular velocity, angular acceleration of a segment | rad/s, rad/s² | fixed frame |
| Joint angles | rad | see below |
| Acceleration with gravity, angular velocity and magnetic field of a sensor | m/s², rad/s, T | sensor |

A missing value is `NaN`. The magnetic field needs `magnetic_unit`, because Xsens does not say its unit.

### Joint angles

Zero is standing with the arms down. Left and right have the same signs.

| Joints | `sagittal` | `frontal` | `transverse` |
|---|---|---|---|
| `hip`, `knee`, `shoulder`, `elbow`, `wrist`, `clavicle`, with `right_` or `left_` | flexion | abduction | internal rotation |
| `ankle`, `toe`, with `right_` or `left_` | up | abduction | internal rotation |
| `l5_s1`, `l4_l3`, `l1_t12`, `t9_t8`, `t1_c7`, `c1_head` | to the front | to the right | to the left |

Three joints differ from the numbers that MVN shows: the toes have the other sign, the elbow has its transverse zero with the palm at the thigh, and the wrist is along the axes of an arm that hangs down.

### Remote control

`addMarker` puts a marker into the recording that MVN makes, to lay it on another recording later. `startRecording` and `stopRecording` need a live session with the suit. All three need the **Remote Control** in the preferences of MVN, with the port of the setting `remote_port`. Its commands are in the [manual of the remote control](https://www.xsens.com/hubfs/Downloads/Manuals/MVN_Time_Code_and_Remote_Control_plug-in_User_Manual.pdf), and `ask` sends any of them.

### When something goes wrong

| What you see | What to do |
|---|---|
| nothing arrives on the port | check that both computers are in the same network, the address of this computer in the Network Streamer, and the firewalls of both computers |
| MVN streams, but without a kind of data | switch it on in the Network Streamer |
| MVN streams another character | set `character` to that number |
| MVN is paused, or silent | let it go on: a recording must play in a loop. With the suit, look if a sensor is off |
| the port is in use | another program of this computer listens to MVN: stop it |
| too little data arrives | close every other window in MVN, and take a cable in place of Wi-Fi |
| the remote control does not answer | switch it on in the preferences of MVN, and compare `remote_port`. If it still does not answer, set `remote_address` to the address of the whole network, as `192.168.1.255` |

## Tests

The unit tests need no device: a small fake stream simulates the behavior of a real MVN.

| Tests | Needs | What they check |
|---|---|---|
| Unit | nothing | reading, names, signs, times and errors |
| Feature | MVN | each feature, one by one |
| Performance | MVN | rate, jitter, and the latency of each layer |

The unit tests:

```bash
make test
```

For the other two, let MVN stream: a recording that plays in a loop is enough. What it does not stream is left out. The last three feature tests ask you to do something. Without them: `--gtest_filter=-Interactive*`. Both take `--port`, and `--remote` for `remote_address`.

```bash
./build/feature_test
```

```bash
./build/performance_test --seconds 60
```

The performance test prints its results, and saves them with all values in `performance_results/`. A failed limit is not always a fault of the software: the network or a busy computer can cause it too.

## Documentation

- **The stream:** [manual of Xsens](https://www.xsens.com/hubfs/Downloads/Manuals/MVN_real-time_network_streaming_protocol_specification.pdf)
- **The remote control:** [manual of Xsens](https://www.xsens.com/hubfs/Downloads/Manuals/MVN_Time_Code_and_Remote_Control_plug-in_User_Manual.pdf)
- **The code:** this writes `build/docs/html/index.html`

```bash
make docs
```

## Contributing

- Install the tools once, and the checks at each commit once in your clone:

```bash
sudo apt install make clang-format clang-tidy cppcheck pre-commit doxygen graphviz
```

```bash
pre-commit install
```

- `make format` corrects the format. `make check` runs everything quick: do it before a push.
- Only the unit tests run on GitHub. Before a pull request, run the feature and performance tests with MVN.
- A new feature needs a test.

## License

MIT, see [LICENSE](LICENSE).
