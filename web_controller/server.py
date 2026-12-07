#!/usr/bin/env python3
"""
Mobile Web RC Controller for ROS 2 (/servo, /motor_cmd, /LEDs, /motor_status).
Zero external dependencies (uses Python stdlib ThreadingHTTPServer + rclpy).
"""

import os
import sys

# Auto-bootstrap ROS 2 Jazzy environment if not already sourced
try:
    import rclpy
except ModuleNotFoundError:
    if "ROS_BOOTSTRAPPED" not in os.environ:
        import subprocess
        os.environ["ROS_BOOTSTRAPPED"] = "1"
        script_path = os.path.abspath(__file__)
        args_str = " ".join(f'"{a}"' for a in sys.argv[1:])
        cmd = (
            'source ~/.bashrc 2>/dev/null; '
            'source /opt/ros/jazzy/setup.bash 2>/dev/null; '
            f'exec python3 -u "{script_path}" {args_str}'
        )
        sys.exit(subprocess.call(["/bin/bash", "-c", cmd]))
    else:
        print(
            "[Error] rclpy could not be found. Please ensure ROS 2 Jazzy is installed in /opt/ros/jazzy.",
            file=sys.stderr,
        )
        raise

import argparse
import json
import signal
import socket
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int8, String


WEB_DIR = Path(__file__).resolve().parent


def _iface_priority(iface: str, ip: str) -> tuple[int, str]:
    """Sort Wi-Fi/Ethernet LAN interfaces first and VPN/tunnel/virtual interfaces last."""
    low = iface.lower()
    if low.startswith(("wg", "tun", "tap", "tailscale", "docker", "br-", "veth", "virbr")):
        return (3, iface)
    if low.startswith(("wlo", "wlan", "wifi", "wlx")):
        return (0, iface)
    if low.startswith(("eth", "enp", "eno", "ens")):
        return (1, iface)
    if ip.startswith("192.168."):
        return (1, iface)
    return (2, iface)


def get_lan_ips() -> list[tuple[str, str]]:
    """Return sorted (interface, ipv4) pairs for reachable local addresses (excluding lo)."""
    results: list[tuple[str, str]] = []
    try:
        out = subprocess.check_output(
            ["ip", "-4", "-brief", "addr"], text=True, timeout=2
        )
        for line in out.splitlines():
            parts = line.split()
            if len(parts) < 3:
                continue
            iface = parts[0]
            if iface == "lo":
                continue
            for token in parts[2:]:
                ip = token.split("/", 1)[0]
                if "." in ip and not ip.startswith("127."):
                    results.append((iface, ip))
                    break
    except Exception:
        pass

    if not results:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect(("8.8.8.8", 80))
                results.append(("default", s.getsockname()[0]))
        except OSError:
            results.append(("lo", "127.0.0.1"))

    results.sort(key=lambda item: _iface_priority(item[0], item[1]))
    return results


class WebRCControllerNode(Node):
    """ROS 2 bridge node for mobile web RC control."""

    SERVO_MIN = -6
    SERVO_MAX = 6
    RPM_MIN = -500
    RPM_MAX = 500
    WATCHDOG_TIMEOUT_SEC = 1.5

    def __init__(self):
        super().__init__("web_rc_controller")

        qos_cmd = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        qos_telemetry = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # Publishers matching ESP32 v3 & Webots controllers (RELIABLE QoS)
        self.servo_pub = self.create_publisher(Int8, "/servo", qos_cmd)
        self.motor_cmd_pub = self.create_publisher(String, "/motor_cmd", qos_cmd)
        self.leds_pub = self.create_publisher(Int8, "/LEDs", qos_cmd)

        # Subscriber for motor state feedback (BEST_EFFORT QoS)
        self.status_sub = self.create_subscription(
            Int8, "/motor_status", self.motor_status_callback, qos_telemetry
        )

        self._state_lock = threading.Lock()
        self.current_servo = 0
        self.current_rpm = 0
        self.motor_status = 0
        self.last_command_time = time.monotonic()

        self.watchdog_timer = self.create_timer(0.2, self._watchdog_tick)

    def touch_watchdog(self):
        with self._state_lock:
            self.last_command_time = time.monotonic()

    def _watchdog_tick(self):
        with self._state_lock:
            elapsed = time.monotonic() - self.last_command_time
            active = (self.current_rpm != 0) or (self.current_servo != 0)
        if active and elapsed > self.WATCHDOG_TIMEOUT_SEC:
            self.get_logger().warn(
                f"Watchdog timeout ({elapsed:.2f}s > {self.WATCHDOG_TIMEOUT_SEC}s): sending emergency stop"
            )
            self.emergency_stop()

    def set_servo(self, val: int) -> int:
        clamped = max(self.SERVO_MIN, min(self.SERVO_MAX, int(round(val))))
        msg = Int8()
        msg.data = clamped
        self.servo_pub.publish(msg)
        with self._state_lock:
            self.current_servo = clamped
            self.last_command_time = time.monotonic()
        return clamped

    def set_motor_rpm(self, rpm: int) -> int:
        clamped = max(self.RPM_MIN, min(self.RPM_MAX, int(round(rpm))))
        msg = String()
        msg.data = "x" if clamped == 0 else f"s {clamped}"
        self.motor_cmd_pub.publish(msg)
        with self._state_lock:
            self.current_rpm = clamped
            self.last_command_time = time.monotonic()
        return clamped

    def emergency_stop(self):
        stop_msg = String()
        stop_msg.data = "x"
        self.motor_cmd_pub.publish(stop_msg)

        servo_msg = Int8()
        servo_msg.data = 0
        self.servo_pub.publish(servo_msg)

        with self._state_lock:
            self.current_rpm = 0
            self.current_servo = 0
            self.last_command_time = time.monotonic()

    def set_leds(self, code: int) -> int:
        clamped = max(0, min(7, int(code)))
        msg = Int8()
        msg.data = clamped
        self.leds_pub.publish(msg)
        return clamped

    def get_status(self) -> dict:
        with self._state_lock:
            return {
                "servo": self.current_servo,
                "rpm": self.current_rpm,
                "motor_status": self.motor_status,
            }

    def motor_status_callback(self, msg: Int8):
        with self._state_lock:
            self.motor_status = int(msg.data)


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def make_handler(ros_node: WebRCControllerNode):
    index_path = WEB_DIR / "index.html"

    class RCRequestHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format, *args):
            # Keep terminal clean during rapid slider updates
            pass

        def _send_json(self, code: int, payload: dict):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> dict:
            length = int(self.headers.get("Content-Length", "0") or 0)
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            return json.loads(raw.decode("utf-8"))

        def do_GET(self):
            path = self.path.split("?", 1)[0]

            if path in ("/", "/index.html"):
                try:
                    data = index_path.read_bytes()
                except FileNotFoundError:
                    self._send_json(404, {"error": "index.html not found"})
                    return
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
                return

            if path == "/api/status":
                self._send_json(200, ros_node.get_status())
                return

            self._send_json(404, {"error": "Not found"})

        def do_POST(self):
            path = self.path.split("?", 1)[0]

            if path == "/api/control":
                try:
                    data = self._read_json_body()
                except Exception:
                    self._send_json(400, {"error": "Invalid JSON"})
                    return

                if data.get("stop"):
                    ros_node.emergency_stop()
                else:
                    if "servo" in data and data["servo"] is not None:
                        ros_node.set_servo(data["servo"])
                    if "rpm" in data and data["rpm"] is not None:
                        ros_node.set_motor_rpm(data["rpm"])
                    ros_node.touch_watchdog()

                self._send_json(200, ros_node.get_status())
                return

            if path == "/api/leds":
                try:
                    data = self._read_json_body()
                except Exception:
                    self._send_json(400, {"error": "Invalid JSON"})
                    return
                if "code" not in data:
                    self._send_json(400, {"error": "Missing 'code'"})
                    return
                code = ros_node.set_leds(data["code"])
                self._send_json(200, {"code": code})
                return

            if path == "/api/heartbeat":
                ros_node.touch_watchdog()
                self._send_json(200, ros_node.get_status())
                return

            self._send_json(404, {"error": "Not found"})

    return RCRequestHandler


def main():
    parser = argparse.ArgumentParser(description="Mobile Web RC Controller for ROS 2")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port (default: 8080)")
    args = parser.parse_args()

    rclpy.init()
    node = WebRCControllerNode()
    httpd = ReusableThreadingHTTPServer((args.host, args.port), make_handler(node))

    http_thread = threading.Thread(target=httpd.serve_forever, daemon=True)
    http_thread.start()

    print("=" * 60)
    print("  Web RC Controller running!")
    for iface, ip in get_lan_ips():
        print(f"  Phone URL ({iface}): http://{ip}:{args.port}")
    print(f"  Local URL          : http://127.0.0.1:{args.port}")
    print("  Topics             : /servo, /motor_cmd, /LEDs, /motor_status")
    print("=" * 60)

    stop_event = threading.Event()

    def handle_sig(signum, frame):
        stop_event.set()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        while rclpy.ok() and not stop_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        print("\nShutting down: sending emergency stop...")
        try:
            node.emergency_stop()
        except Exception:
            pass
        httpd.shutdown()
        httpd.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
