import csv
import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

MEAS_COLS = [
    "utc", "mission_id", "station_id", "request_id", "sample_seq",
    "is_cached_repeat", "temp_c", "humidity_pct", "dew_point_c",
    "abs_humidity_g_m3", "vpd_kpa", "dtemp_c_per_min", "drh_pct_per_min",
    "sample_age_ms", "serial_rtt_ms", "dht_ok", "dht_err",
    "dht_err_rate_pct", "crc_err", "crc_retries", "free_heap_b", "uptime_s",
]

MISS_COLS = [
    "mission_id", "start_utc", "end_utc", "outcome", "fault_reason",
    "mission_duration_s", "travel_out_s", "measure_s", "return_s",
    "target_x", "target_y", "stop_x", "stop_y", "final_pos_error",
    "path_efficiency",
]

FAULT_COLS = [
    "utc", "mission_id", "fault_type", "detection_latency_s",
    "recovery_action", "recovered",
]


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def ensure_csv(path: Path, header: list[str]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.exists():
        with path.open("w", newline="") as f:
            csv.writer(f).writerow(header)


class MissionV2(Node):
    def __init__(self):
        super().__init__("inspection_mission_v2")
        self.declare_parameter("station_id", "S1")
        self.declare_parameter("target_x", 8.0)
        self.declare_parameter("target_y", 8.0)
        self.declare_parameter("samples_per_station", 3)
        self.declare_parameter("kp_lin", 1.0)
        self.declare_parameter("kp_ang", 3.0)
        self.declare_parameter("arrival_tol", 0.15)

        self.station_id = str(self.get_parameter("station_id").value)
        self.target_xy = (
            float(self.get_parameter("target_x").value),
            float(self.get_parameter("target_y").value),
        )
        self.samples_per_station = int(
            self.get_parameter("samples_per_station").value
        )
        self.kp_lin = float(self.get_parameter("kp_lin").value)
        self.kp_ang = float(self.get_parameter("kp_ang").value)
        self.arrival_tol = float(self.get_parameter("arrival_tol").value)

        results_dir = Path(__file__).resolve().parents[1] / "results"
        self.meas_path = results_dir / "measurements.csv"
        self.miss_path = results_dir / "missions.csv"
        self.fault_path = results_dir / "fault_events.csv"
        ensure_csv(self.meas_path, MEAS_COLS)
        ensure_csv(self.miss_path, MISS_COLS)
        ensure_csv(self.fault_path, FAULT_COLS)

        with self.miss_path.open("r", newline="") as f:
            self.mission_num = max(0, sum(1 for _ in f) - 1)

        self.pose = None
        self.pose_time = 0.0
        self.state = "IDLE"
        self.future = None
        self.target = None
        self.home = None
        self.deadline = 0.0

        # Per-mission tracking
        self.mission_id = ""
        self.start_utc = ""
        self.t_start = 0.0
        self.t_phase = 0.0
        self.travel_out_s = ""
        self.measure_s = ""
        self.return_s = ""
        self.stop_x = ""
        self.stop_y = ""
        self.final_pos_error = ""
        self.path_efficiency = ""
        self.straight_out_dist = 0.0
        self.actual_out_dist = 0.0
        self.prev_x = None
        self.prev_y = None
        self.fresh_count = 0
        self.mission_seen_seqs = set()
        self.next_poll_mono = 0.0

        # Cross-mission fresh sample tracking (for derivatives & reset check)
        self.last_uptime_s = None
        self.last_fresh_seq = None
        self.last_fresh_mono = None
        self.last_fresh_temp = None
        self.last_fresh_rh = None

        self.cmd = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.status = self.create_publisher(String, "/inspection/status", 10)
        self.create_subscription(Pose, "/turtle1/pose", self.on_pose, 10)
        self.create_subscription(Empty, "/inspection/start", self.start, 10)
        self.create_subscription(Empty, "/inspection/cancel", self.cancel, 10)
        self.client = self.create_client(Trigger, "/station/read")

        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(
            f"Mission v2 ready (target={self.target_xy}, "
            f"samples={self.samples_per_station}, kp_lin={self.kp_lin}, kp_ang={self.kp_ang})"
        )

    def publish_status(self):
        self.status.publish(String(data=self.state))

    def append_row(self, path: Path, cols: list[str], data: dict):
        with path.open("a", newline="") as f:
            csv.DictWriter(f, fieldnames=cols).writerow(data)

    def log_fault(self, fault_type: str, latency_s: float, action: str, recovered: str):
        self.append_row(
            self.fault_path,
            FAULT_COLS,
            {
                "utc": utc_now(),
                "mission_id": self.mission_id or "PREFLIGHT",
                "fault_type": fault_type,
                "detection_latency_s": round(max(0.0, latency_s), 3),
                "recovery_action": action,
                "recovered": recovered,
            },
        )

    def finalize_mission(self, outcome: str, reason: str = ""):
        dur = round(time.monotonic() - self.t_start, 3) if self.t_start else 0.0
        self.append_row(
            self.miss_path,
            MISS_COLS,
            {
                "mission_id": self.mission_id,
                "start_utc": self.start_utc,
                "end_utc": utc_now(),
                "outcome": outcome,
                "fault_reason": reason,
                "mission_duration_s": dur,
                "travel_out_s": self.travel_out_s,
                "measure_s": self.measure_s,
                "return_s": self.return_s,
                "target_x": self.target_xy[0],
                "target_y": self.target_xy[1],
                "stop_x": self.stop_x,
                "stop_y": self.stop_y,
                "final_pos_error": self.final_pos_error,
                "path_efficiency": self.path_efficiency,
            },
        )
        self.state = outcome
        self.get_logger().info(f"{self.mission_id} -> {outcome} {reason}".strip())
        self.publish_status()

    def on_pose(self, msg: Pose):
        self.pose = msg
        self.pose_time = time.monotonic()
        if self.state == "TRAVELLING" and self.prev_x is not None:
            self.actual_out_dist += math.hypot(msg.x - self.prev_x, msg.y - self.prev_y)
            self.prev_x = msg.x
            self.prev_y = msg.y

    def stop(self):
        self.cmd.publish(Twist())

    def fail(self, reason: str, fault_type: str = "RUNTIME_FAULT"):
        self.stop()
        lat = time.monotonic() - self.t_phase if self.t_phase else 0.0
        self.log_fault(fault_type, lat, "explicit_restart_required", "pending")
        if self.mission_id:
            self.finalize_mission("FAULT", reason)
        else:
            self.state = "FAULT"
            self.get_logger().error(f"FAULT: {reason}")
            self.publish_status()

    def start(self, msg):
        if self.state not in {"IDLE", "COMPLETE", "FAULT", "CANCELLED"}:
            self.get_logger().warning("Mission already active; start ignored.")
            return
        if self.future is not None:
            if not self.future.done():
                self.get_logger().warning("Wait for pending serial call to finish.")
                return
            self.future = None

        now = time.monotonic()
        if self.pose is None or now - self.pose_time > 1.0:
            self.mission_id = ""
            self.t_phase = now
            self.fail("No fresh simulator pose", "POSE_MISSING")
            return
        if not self.client.service_is_ready():
            self.mission_id = ""
            self.t_phase = now
            self.fail("Station bridge unavailable", "BRIDGE_UNAVAILABLE")
            return

        self.mission_num += 1
        self.mission_id = f"M{self.mission_num:04d}"
        self.start_utc = utc_now()
        self.t_start = now
        self.t_phase = now
        self.travel_out_s = ""
        self.measure_s = ""
        self.return_s = ""
        self.stop_x = ""
        self.stop_y = ""
        self.final_pos_error = ""
        self.path_efficiency = ""

        self.home = (self.pose.x, self.pose.y)
        self.target = self.target_xy
        self.straight_out_dist = math.hypot(
            self.target[0] - self.home[0], self.target[1] - self.home[1]
        )
        self.actual_out_dist = 0.0
        self.prev_x, self.prev_y = self.home
        self.fresh_count = 0
        self.mission_seen_seqs = set()
        self.deadline = now + 30.0
        self.state = "TRAVELLING"
        self.get_logger().info(f"{self.mission_id} -> TRAVELLING to {self.target}")
        self.publish_status()

    def cancel(self, msg):
        if self.state in {"TRAVELLING", "MEASURING", "RETURNING"}:
            self.stop()
            lat = time.monotonic() - self.t_phase
            self.log_fault("USER_CANCEL", lat, "explicit_restart_required", "true")
            self.finalize_mission("CANCELLED", "user_cancel")

    def drive(self) -> bool:
        dx = self.target[0] - self.pose.x
        dy = self.target[1] - self.pose.y
        dist = math.hypot(dx, dy)
        if dist < self.arrival_tol:
            self.stop()
            return True
        err = (math.atan2(dy, dx) - self.pose.theta + math.pi) % (2.0 * math.pi) - math.pi
        cmd = Twist()
        cmd.angular.z = max(-2.0, min(2.0, self.kp_ang * err))
        if abs(err) < 0.4:
            cmd.linear.x = min(1.5, self.kp_lin * dist)
        self.cmd.publish(cmd)
        return False

    def record_measurement(self, data: dict) -> bool:
        now = time.monotonic()
        seq = data["sample_seq"]
        uptime_s = data["uptime_s"]

        if self.last_uptime_s is not None and uptime_s < self.last_uptime_s:
            self.mission_seen_seqs.clear()
            self.last_fresh_seq = None
            self.last_fresh_mono = None
            self.log_fault("ESP_RESET_DETECTED", 0.0, "auto_rebaseline", "true")
        self.last_uptime_s = uptime_s

        is_cached = (seq in self.mission_seen_seqs) or (seq == self.last_fresh_seq)
        dtemp = ""
        drh = ""
        if not is_cached and self.last_fresh_mono is not None:
            dt_min = (now - self.last_fresh_mono) / 60.0
            if dt_min > 0.0:
                dtemp = round((data["temperature_c"] - self.last_fresh_temp) / dt_min, 3)
                drh = round((data["humidity_pct"] - self.last_fresh_rh) / dt_min, 3)

        self.append_row(
            self.meas_path,
            MEAS_COLS,
            {
                "utc": utc_now(),
                "mission_id": self.mission_id,
                "station_id": self.station_id,
                "request_id": data["request_id"],
                "sample_seq": seq,
                "is_cached_repeat": is_cached,
                "temp_c": data["temperature_c"],
                "humidity_pct": data["humidity_pct"],
                "dew_point_c": data["dew_point_c"],
                "abs_humidity_g_m3": data["abs_humidity_g_m3"],
                "vpd_kpa": data["vpd_kpa"],
                "dtemp_c_per_min": dtemp,
                "drh_pct_per_min": drh,
                "sample_age_ms": data["sample_age_ms"],
                "serial_rtt_ms": data["serial_rtt_ms"],
                "dht_ok": data["dht_ok"],
                "dht_err": data["dht_err"],
                "dht_err_rate_pct": data["dht_err_rate_pct"],
                "crc_err": data["crc_err"],
                "crc_retries": data["crc_retries"],
                "free_heap_b": data["free_heap_b"],
                "uptime_s": uptime_s,
            },
        )

        if not is_cached:
            self.mission_seen_seqs.add(seq)
            self.last_fresh_seq = seq
            self.last_fresh_mono = now
            self.last_fresh_temp = data["temperature_c"]
            self.last_fresh_rh = data["humidity_pct"]
            return True
        return False

    def tick(self):
        now = time.monotonic()
        if self.state in {"TRAVELLING", "RETURNING"}:
            if now - self.pose_time > 1.0:
                self.fail("Simulator pose timeout", "POSE_TIMEOUT")
                return
            if now > self.deadline:
                self.fail("Movement timeout", "MOVE_TIMEOUT")
                return
            if not self.drive():
                return

            if self.state == "RETURNING":
                self.return_s = round(now - self.t_phase, 3)
                self.finalize_mission("COMPLETE")
                return

            # Arrived at station
            self.travel_out_s = round(now - self.t_phase, 3)
            self.t_phase = now
            self.stop_x = round(self.pose.x, 4)
            self.stop_y = round(self.pose.y, 4)
            self.final_pos_error = round(
                math.hypot(self.target[0] - self.pose.x, self.target[1] - self.pose.y), 4
            )
            if self.actual_out_dist > 0.0 and self.straight_out_dist > 0.0:
                self.path_efficiency = round(
                    min(1.0, self.straight_out_dist / self.actual_out_dist), 4
                )
            else:
                self.path_efficiency = 1.0

            self.deadline = now + max(18.0, self.samples_per_station * 8.0)
            self.next_poll_mono = now
            self.future = self.client.call_async(Trigger.Request())
            self.state = "MEASURING"
            self.get_logger().info(f"{self.mission_id} -> MEASURING")
            self.publish_status()

        elif self.state == "MEASURING":
            if now > self.deadline:
                self.fail("Measurement dwell timeout", "STATION_TIMEOUT")
                return

            if self.future is None:
                if now >= self.next_poll_mono:
                    self.future = self.client.call_async(Trigger.Request())
                return

            if not self.future.done():
                return

            try:
                res = self.future.result()
            except Exception as exc:
                self.future = None
                self.fail(str(exc), "SERVICE_EXCEPTION")
                return

            self.future = None
            if not res.success:
                self.fail(res.message, "STATION_READ_ERROR")
                return

            data = json.loads(res.message)
            is_fresh = self.record_measurement(data)
            if is_fresh:
                self.fresh_count += 1
                self.get_logger().info(
                    f"{self.mission_id} sample {self.fresh_count}/{self.samples_per_station} "
                    f"seq={data['sample_seq']} T={data['temperature_c']}C "
                    f"RH={data['humidity_pct']}% RTT={data['serial_rtt_ms']}ms"
                )

            if self.fresh_count >= self.samples_per_station:
                self.measure_s = round(now - self.t_phase, 3)
                self.t_phase = now
                self.target = self.home
                self.deadline = now + 30.0
                self.state = "RETURNING"
                self.get_logger().info(f"{self.mission_id} -> RETURNING")
                self.publish_status()
            else:
                self.next_poll_mono = now + (2.6 if is_fresh else 1.0)


def main():
    rclpy.init()
    node = MissionV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

