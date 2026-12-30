# ROS 2 + ESP8266 DHT22 Inspection Station

A ROS 2 Jazzy demonstrator connecting a simulated inspection robot in **Turtlesim** with a physical **ESP8266–DHT22 sensor station** over USB UART.

Version 2 adds CRC-8/SMBUS frame validation, fixed-buffer firmware, device diagnostics, multi-sample inspection dwell, calculated humidity metrics, and reproducible validation plots.

> **Scope:** Robot motion is simulated. Sensor acquisition and UART communication use physical ESP8266 hardware. This project demonstrates embedded integration and testing; it is not autonomous physical navigation or calibrated laboratory instrumentation.

## Overview

The mission controller sends the simulated robot to an inspection point at `(8.0, 8.0)`. At the station, it requests measurements until three distinct, valid sensor samples have been collected, records the results, and returns the robot home.

Sensor errors, communication failures, and mission cancellation are handled explicitly.

## Key Features

- ROS 2 coordination of simulated motion and physical sensor acquisition
- DHT22 sampling at 2.5-second intervals
- CRC-8/SMBUS validation of framed serial messages
- Fixed-size firmware buffers instead of dynamic Arduino `String` processing
- Request-response validation and corrupt-frame retry handling
- Fresh-sample tracking through `sample_seq`
- Three-sample inspection dwell
- Sensor, communication, heap, and uptime diagnostics
- Calculated dew point, absolute humidity, and vapor pressure deficit
- UART round-trip timing
- CSV logging and validation plots
- Mission cancellation and explicit fault handling

## Architecture

```mermaid
flowchart TD
    User["Start / cancel"] --> Mission["Mission controller"]
    Mission <-->|"Velocity / pose"| Simulator["Turtlesim"]
    Mission <-->|"Measurement service"| Bridge["Python serial bridge"]
    Bridge <-->|"CRC-framed USB UART"| MCU["ESP8266 + DHT22"]
    Mission --> CSV["CSV results"]
    CSV --> Plots["Validation plots"]
```

### Components

| Component | Responsibility |
|---|---|
| `inspection_station.ino` | Samples the DHT22, processes commands, frames replies, and reports diagnostics |
| `protocol_v2.py` | Validates serial frames and measurement fields |
| `bridge_v2.py` | Connects the serial station to ROS 2, derives humidity metrics, and measures serial round-trip time |
| `turtlesim_node` | Simulates robot motion and publishes pose |
| `mission_v2.py` | Coordinates travel, inspection dwell, return, cancellation, and logging |

ROS 2 runs on the Ubuntu host. The ESP8266 runs Arduino firmware and communicates through a Python serial bridge; this implementation does not use micro-ROS.

## Hardware

- ESP8266 development board with CP2102 USB-UART bridge
- DHT22 / AM2302 sensor
- USB data cable
- Breadboard and jumper wires
- 10 kΩ pull-up resistor for a bare sensor without an onboard pull-up

### Wiring

| DHT22 connection | ESP8266 connection |
|---|---|
| VCC | 3V3 |
| GND | GND |
| DATA | GPIO5 |

On NodeMCU and Wemos D1 mini boards, **D1 corresponds to GPIO5**. The firmware pin number must match the board’s GPIO mapping.

For a bare four-pin DHT22, connect a 10 kΩ pull-up resistor between DATA and 3V3. Check the actual sensor labels because breakout module pin orders may differ.

Disconnect power before changing wiring. Do not apply 5 V signals to ESP8266 GPIO.

## Software Environment

| Item | Version / technology |
|---|---|
| Operating system | Ubuntu 24.04.3 LTS |
| ROS distribution | ROS 2 Jazzy |
| Simulator | Turtlesim |
| Firmware | Arduino framework for ESP8266 |
| Host software | Python 3 |
| Serial communication | USB UART |
| Python dependencies | `rclpy`, `pyserial`, `pytest`, `matplotlib` |

## Repository Layout

```text
.
├── firmware/
│   └── inspection_station/
│       └── inspection_station.ino
├── host/
│   ├── bridge_v2.py
│   ├── protocol_v2.py
│   └── mission_v2.py
├── results/
└── README.md
```

Validation scripts, test files, and supporting documentation should be included alongside the implementation so results can be reproduced.

## Installation

### 1. Install ROS 2 Jazzy

Follow the official installation instructions:

https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html

Install the required additional packages:

```bash
sudo apt update

sudo apt install \
  ros-jazzy-turtlesim \
  python3-serial \
  python3-pytest \
  python3-matplotlib
```

Source ROS 2 in every terminal used for the project:

```bash
source /opt/ros/jazzy/setup.bash
```

### 2. Configure the ESP8266 Toolchain

In Arduino IDE, add the following URL under **Additional Boards Manager URLs**:

```text
https://arduino.esp8266.com/stable/package_esp8266com_index.json
```

Install the ESP8266 board package and select the board matching your hardware.

Install the DHT sensor library used by the firmware and its required dependencies.

Upload:

```text
firmware/inspection_station/inspection_station.ino
```

### 3. Identify the Serial Device

```bash
ls /dev/serial/by-id/
```

Alternatively:

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

Prefer the persistent `/dev/serial/by-id/` path when available.

If access is denied:

```bash
sudo usermod -aG dialout "$USER"
```

Log out and back in afterward. Close Arduino Serial Monitor before opening the device from Python.

## Running the Project

Run commands from the repository root in separate terminals.

### Terminal 1 — Sensor Bridge

Set the serial device and communication settings in `bridge_v2.py`, or through its configured ROS parameters, before starting.

```bash
source /opt/ros/jazzy/setup.bash
python3 host/bridge_v2.py
```

### Terminal 2 — Simulator

```bash
source /opt/ros/jazzy/setup.bash
ros2 run turtlesim turtlesim_node
```

### Terminal 3 — Mission Controller

```bash
source /opt/ros/jazzy/setup.bash
python3 host/mission_v2.py
```

### Terminal 4 — Start a Mission

```bash
source /opt/ros/jazzy/setup.bash

ros2 topic pub --once \
  /inspection/start std_msgs/msg/Empty "{}"
```

### Request a Measurement Directly

```bash
ros2 service call \
  /station/read std_srvs/srv/Trigger "{}"
```

### Monitor Mission Status

```bash
ros2 topic echo /inspection/status
```

### Cancel a Mission

```bash
ros2 topic pub --once \
  /inspection/cancel std_msgs/msg/Empty "{}"
```

Do not run another velocity controller, such as keyboard teleoperation, during an automated mission.

## ROS 2 Interfaces

| Interface | Type | Purpose |
|---|---|---|
| `/turtle1/pose` | `turtlesim/msg/Pose` | Simulated position feedback |
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | Simulated velocity commands |
| `/station/read` | `std_srvs/srv/Trigger` | Validated measurement request with a JSON response |
| `/inspection/start` | `std_msgs/msg/Empty` | Start an inspection mission |
| `/inspection/cancel` | `std_msgs/msg/Empty` | Cancel an active mission |
| `/inspection/status` | `std_msgs/msg/String` | Report the current mission state |

## Mission Workflow

1. Receive a start command.
2. Travel to `(8.0, 8.0)` using simulated pose feedback.
3. Stop at the inspection point.
4. Collect three distinct, valid `sample_seq` readings.
5. Log measurements and diagnostics.
6. Return to the starting position.
7. Report `COMPLETE`.

### States

| State | Meaning |
|---|---|
| `IDLE` | Waiting for a mission |
| `TRAVELLING` | Moving toward the inspection point |
| `MEASURING` | Collecting fresh station samples |
| `RETURNING` | Moving back to the starting position |
| `COMPLETE` | Mission finished successfully |
| `FAULT` | Mission cannot continue |
| `CANCELLED` | Mission cancelled by the user |

Repeated replies containing the same sample sequence must not count as additional fresh samples. MCU restart and sample-sequence reset behavior should be considered when interpreting recorded data.

## UART Frame Validation

Version 2 uses **CRC-8/SMBUS**, represented by a hexadecimal `*XX` suffix.

The firmware and host must agree on:

- Frame structure and line ending
- Exact bytes covered by the CRC
- CRC parameters and hexadecimal representation
- Maximum frame length
- Request-ID matching
- Retry limits and timeout behavior

CRC provides accidental corruption detection. It does not provide authentication, encryption, or protection against deliberate message modification.

Fixed buffers bound message storage. They do not, by themselves, establish deterministic execution time.

## Sensor Freshness and Diagnostics

The station reports:

| Field | Purpose |
|---|---|
| `sample_seq` | Tracks sensor samples and distinguishes repeated responses |
| `dht_ok` | Indicates sensor-read validity according to the firmware |
| `dht_err` | Reports DHT error diagnostics |
| `crc_err` | Reports CRC-related diagnostics |
| `free_heap_b` | Available heap in bytes |
| `uptime_s` | MCU uptime in seconds |
| `serial_rtt_ms` | Host-measured UART request-response time |

Counter definitions and reset behavior should be documented with the firmware.

**Serial round-trip time is not sensor acquisition time.** A fast response may contain a cached sample. Interpret it together with sample sequence and freshness information.

## Derived Environmental Metrics

The bridge calculates:

- **Dew point:** estimated temperature at which condensation would begin under the equation’s assumptions
- **Absolute humidity:** estimated water-vapor mass per unit air volume
- **Vapor pressure deficit (VPD):** difference between saturation vapor pressure and actual vapor pressure

These are calculated estimates based on DHT22 temperature and relative humidity, not independently measured quantities.

The implementation should document the equations, constants, units, valid input ranges, and handling of invalid inputs. Sensor uncertainty also affects the derived values.

## Logging and Validation

The mission writes normalized CSV results to `results/`.

Use the recorded data to examine:

- Mission outcomes and failure reasons
- Fresh-sample collection during dwell
- UART round-trip timing
- Temperature and humidity
- Derived environmental metrics
- Error counters, uptime, and heap observations

Keep raw data alongside plotting scripts. Document the exact plotting commands and input filenames used to generate each figure.

### Validation Checklist

| Test | Expected behavior |
|---|---|
| Normal mission | Three distinct valid samples collected; robot returns home |
| Corrupted serial frame | CRC failure detected; retry or explicit failure |
| Repeated sample sequence | Not counted as a new sample |
| Invalid sensor data | Rejected or reported as a fault |
| Serial disconnection | Bounded failure without false mission completion |
| Station dwell timeout | Mission faults rather than waiting indefinitely |
| Cancellation | Motion stops and mission progression ends |
| MCU restart | Reset is recognized or handled without accepting stale data |
| Reconnection | Recovery follows the documented retry procedure |
| Plot regeneration | Figures can be recreated from saved CSVs |

Record actual results, test conditions, and limitations. Do not substitute expected behavior for measured evidence.

## Limitations

- Robot motion is simulated in Turtlesim.
- No physical navigation, obstacle avoidance, or SLAM is implemented.
- The DHT22 is not calibrated by this project.
- Derived humidity metrics inherit sensor and model uncertainty.
- CRC detects corruption but does not secure the communication channel.
- The service uses a JSON payload rather than a custom typed ROS interface.
- Software cancellation is not a certified emergency-stop mechanism.

## Future Improvements

- Custom ROS 2 measurement and diagnostic interfaces
- Mission action with feedback and cancellation
- ROS 2 package and launch-file integration
- Automated end-to-end fault-injection tests
- Comparison against a reference environmental instrument
- Physical actuator or sample-positioning station integration

## References

- [ROS 2 Jazzy documentation](https://docs.ros.org/en/jazzy/)
- [ESP8266 Arduino Core documentation](https://arduino-esp8266.readthedocs.io/en/stable/)
- [Adafruit DHT sensor library](https://github.com/adafruit/DHT-sensor-library)
- [pySerial documentation](https://pyserial.readthedocs.io/en/latest/)
