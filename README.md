# ROS 2 + ESP8266 DHT22 Inspection Station

A ROS 2 Jazzy demonstrator that coordinates a simulated inspection robot (**Turtlesim**) with a physical **ESP8266 + DHT22** sensor station over USB UART. The v2 upgrade focuses on transport integrity (**CRC-8/SMBUS**), deterministic fixed-buffer firmware, **psychrometric derivations** (dew point, absolute humidity, VPD), multi-sample station dwell logging, and reproducible validation plots.

> **Scope note:** Robot motion is simulated in Turtlesim. Sensor acquisition, DHT22 timing, and UART framing run on physical ESP8266 hardware. This project is a learning and systems-integration demonstrator—not autonomous physical navigation or calibrated laboratory instrumentation.

---

## Architecture & Interfaces

Four components split clear responsibilities[cite: 2]:

1. **`firmware/inspection_station/inspection_station.ino`** — Polls the DHT22 every 2.5 s using fixed `char` buffers (no `String` heap churn), frames replies with **CRC-8/SMBUS (`*XX`)**, and reports `sample_seq`, `dht_ok`, `dht_err`, `crc_err`, `free_heap_b`, and `uptime_s`.
2. **`host/bridge_v2.py` + `host/protocol_v2.py`** — Exposes `/station/read` (`std_srvs/srv/Trigger`), verifies CRC-8 and numeric plausibility bounds, retries corrupt frames, derives dew point / absolute humidity / VPD, and measures UART round-trip time (`serial_rtt_ms`).
3. **Turtlesim (`turtlesim_node`)** — Supplies `/turtle1/pose` and consumes `/turtle1/cmd_vel`.
4. **`host/mission_v2.py`** — Drives the turtle to `(8.0, 8.0)`, dwells until **3 fresh `sample_seq` readings** are collected, returns home, supports cancellation and explicit fault handling, and writes normalized CSVs to `results/`.

| Interface | Type | Purpose |
|---|---|---|
| `/turtle1/pose` | `turtlesim/msg/Pose` | Simulator position feedback[cite: 2] |
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity commands to the turtle[cite: 2] |
| `/station/read` | `std_srvs/srv/Trigger` | Requests a CRC-8 validated DHT22 reading (JSON payload)[cite: 2, 7] |
| `/inspection/start` | `std_msgs/msg/Empty` | Starts a mission[cite: 2] |
| `/inspection/cancel` | `std_msgs/msg/Empty` | Cancels an active mission and stops motion[cite: 2, 13] |
| `/inspection/status` | `std_msgs/msg/String` | Publishes state (`IDLE`, `TRAVELLING`, `MEASURING`, `RETURNING`, `COMPLETE`, `FAULT`, `CANCELLED`)[cite: 2, 11, 13] |

---

## Hardware & Software Environment

- **Host OS / ROS:** Ubuntu 24.04.3 LTS, ROS 2 Jazzy (`ros-jazzy-desktop`, `ros-jazzy-turtlesim`)[cite: 1, 3]
- **Python deps:** `python3-serial`, `python3-pytest`, `python3-matplotlib`[cite: 3]
- **MCU / Sensor:** ESP8266 DevKit (CP2102 USB-UART bridge) + DHT22 (AM2302)[cite: 1, 4]
- **Wiring (3.3 V logic):**
  - `VCC` → `3V3`[cite: 4]
  - `GND` → `GND`[cite: 4]
  - `DATA` → `GPIO5` (`D1` on NodeMCU / Wemos D1 mini; bare 4-pin sensors require a `10 kΩ` pull-up between `DATA` and `3V3`)[cite: 4]


