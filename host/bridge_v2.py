import json
import time
import serial
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from protocol_v2 import build_read_command, parse_reply_v2

DEFAULT_PORT = (
    "/dev/serial/by-id/"
    "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
)


class BridgeV2(Node):
    def __init__(self):
        super().__init__("station_bridge_v2")
        self.declare_parameter("port", DEFAULT_PORT)
        self.declare_parameter("max_retries", 2)
        self.port = self.get_parameter("port").value
        self.max_retries = int(self.get_parameter("max_retries").value)
        self.serial = None
        self.counter = 0
        self.service = self.create_service(Trigger, "/station/read", self.read)
        self.get_logger().info(f"Bridge v2 ready on port: {self.port}")

    def close_serial(self):
        if self.serial is not None:
            try:
                self.serial.close()
            except Exception:
                pass
            self.serial = None

    def read(self, request, response):
        crc_retries = 0
        did_reconnect = False
        last_error = "Serial response timeout"

        try:
            if self.serial is None:
                self.serial = serial.Serial(
                    self.port, 115200, timeout=0.1, write_timeout=1.0
                )
                did_reconnect = True
                time.sleep(3.5)  # Allow ESP8266 reset + first DHT22 poll

            for attempt in range(self.max_retries + 1):
                self.counter += 1
                req_id = self.counter
                self.serial.reset_input_buffer()

                t_start = time.monotonic()
                self.serial.write(build_read_command(req_id))
                deadline = t_start + 1.5
                retry_needed = False

                while time.monotonic() < deadline:
                    raw = self.serial.readline()
                    if not raw:
                        continue
                    text = raw.decode("ascii", errors="replace").strip()
                    if not text:
                        continue

                    if text.startswith("ERROR,0,CRC_MISMATCH"):
                        crc_retries += 1
                        last_error = f"MCU CRC_MISMATCH: {text}"
                        retry_needed = True
                        break

                    try:
                        result = parse_reply_v2(text, req_id)
                    except ValueError as exc:
                        msg = str(exc)
                        if (
                            "CRC" in msg
                            or "Malformed" in msg
                            or "Invalid CRC" in msg
                        ):
                            crc_retries += 1
                            last_error = msg
                            retry_needed = True
                            break
                        response.success = False
                        response.message = msg
                        return response

                    if result is not None:
                        rtt_ms = (time.monotonic() - t_start) * 1000.0
                        result["serial_rtt_ms"] = round(rtt_ms, 2)
                        result["crc_retries"] = crc_retries
                        result["did_reconnect"] = did_reconnect
                        response.success = True
                        response.message = json.dumps(result)
                        return response

                if not retry_needed:
                    last_error = "Serial response timeout"
                    if attempt < self.max_retries:
                        crc_retries += 1

            response.success = False
            response.message = last_error
            return response

        except (serial.SerialException, OSError) as exc:
            self.close_serial()
            response.success = False
            response.message = f"Serial error: {exc}"
            return response


def main():
    rclpy.init()
    node = BridgeV2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close_serial()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
