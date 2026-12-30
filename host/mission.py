import csv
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

class Mission(Node):
    def __init__(self):
        super().__init__("inspection_mission")
        self.pose = None
        self.pose_time = 0
        self.state = "IDLE"
        self.future = None
        self.target = None
        self.home = None
        self.deadline = 0
        self.cmd = self.create_publisher(
            Twist, "/turtle1/cmd_vel", 10)
        self.status = self.create_publisher(
            String, "/inspection/status", 10)
        self.create_subscription(
            Pose, "/turtle1/pose", self.on_pose, 10)
        self.create_subscription(
            Empty, "/inspection/start", self.start, 10)
        self.create_subscription(
            Empty, "/inspection/cancel", self.cancel, 10)
        self.client = self.create_client(Trigger, "/station/read")
        self.path = Path(__file__).resolve().parents[1]
        self.path = self.path / "results" / "missions.csv"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if not self.path.exists():
            with self.path.open("w", newline="") as f:
                csv.writer(f).writerow(["utc", "event", "details"])
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.publish_status)

    def publish_status(self):
        self.status.publish(String(data=self.state))

    def record(self, event, details=""):
        with self.path.open("a", newline="") as f:
            csv.writer(f).writerow([
                datetime.now(timezone.utc).isoformat(),
                event, details])

    def change(self, state, details=""):
        self.state = state
        self.record(state, details)
        self.get_logger().info(state + " " + details)
        self.publish_status()

    def on_pose(self, msg):
        self.pose = msg
        self.pose_time = time.monotonic()

    def stop(self):
        self.cmd.publish(Twist())

    def fail(self, reason):
        self.stop()
        self.change("FAULT", reason)

    def start(self, msg):
        if self.state not in {
                "IDLE", "COMPLETE", "FAULT", "CANCELLED"}:
            self.get_logger().warning("Mission already active")
            return
        if self.future is not None:
            if not self.future.done():
                self.get_logger().warning("Wait for pending request")
                return
            self.future = None
        if self.pose is None or time.monotonic()-self.pose_time > 1:
            self.fail("No fresh simulator pose")
            return
        if not self.client.service_is_ready():
            self.fail("Station bridge unavailable")
            return
        self.home = (self.pose.x, self.pose.y)
        self.target = (8.0, 8.0)
        self.deadline = time.monotonic() + 30
        self.change("TRAVELLING")

    def cancel(self, msg):
        if self.state in {"TRAVELLING", "MEASURING", "RETURNING"}:
            self.stop()
            self.change("CANCELLED")

    def drive(self):
        dx = self.target[0] - self.pose.x
        dy = self.target[1] - self.pose.y
        distance = math.hypot(dx, dy)
        if distance < 0.15:
            self.stop()
            return True
        error = (math.atan2(dy, dx)-self.pose.theta+math.pi)
        error = error % (2*math.pi) - math.pi
        command = Twist()
        command.angular.z = max(-2.0, min(2.0, 3*error))
        if abs(error) < 0.4:
            command.linear.x = min(1.5, distance)
        self.cmd.publish(command)
        return False

    def tick(self):
        if self.state in {"TRAVELLING", "RETURNING"}:
            if time.monotonic()-self.pose_time > 1:
                self.fail("Simulator pose timeout")
                return
            if time.monotonic() > self.deadline:
                self.fail("Movement timeout")
                return
            if not self.drive():
                return
            if self.state == "RETURNING":
                self.change("COMPLETE")
                return
            self.future = self.client.call_async(Trigger.Request())
            self.deadline = time.monotonic() + 8
            self.change("MEASURING")
        elif self.state == "MEASURING":
            if self.future.done():
                try:
                    result = self.future.result()
                except Exception as exc:
                    self.future = None
                    self.fail(str(exc))
                    return
                self.future = None
                if not result.success:
                    self.fail(result.message)
                    return
                self.record("MEASUREMENT", result.message)
                self.target = self.home
                self.deadline = time.monotonic() + 30
                self.change("RETURNING")
            elif time.monotonic() > self.deadline:
                self.fail("Station request timeout")

def main():
    rclpy.init()
    node = Mission()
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
