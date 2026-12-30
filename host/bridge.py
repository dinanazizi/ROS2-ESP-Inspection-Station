import json
import time
import serial
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from protocol import parse_reply

class Bridge(Node):
    def __init__(self):
        super().__init__("station_bridge")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.port = self.get_parameter("port").value
        self.serial = None
        self.counter = 0
        self.service = self.create_service(
            Trigger, "/station/read", self.read)
        self.get_logger().info("Ready: " + self.port)

    def read(self, request, response):
        try:
            if self.serial is None:
                self.serial = serial.Serial(
                    self.port, 115200, timeout=0.1,
                    write_timeout=1)
                time.sleep(3)  # Allow board reset and first sample.
            self.counter += 1
            self.serial.reset_input_buffer()
            self.serial.write(f"READ,{self.counter}\n".encode())
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                raw = self.serial.readline()
                if not raw:
                    continue
                result = parse_reply(
                    raw.decode("ascii", errors="replace"),
                    self.counter)
                if result is not None:
                    response.success = True
                    response.message = json.dumps(result)
                    return response
            response.message = "Serial response timeout"
        except ValueError as exc:
            response.message = str(exc)
        except (serial.SerialException, OSError) as exc:
            if self.serial is not None:
                try:
                    self.serial.close()
                except Exception:
                    pass
            self.serial = None
            response.message = "Serial error: " + str(exc)
        response.success = False
        return response

def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.serial is not None:
            node.serial.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
