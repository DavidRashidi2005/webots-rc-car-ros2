#!/usr/bin/env python3
"""
ideal_driver controller - Ultra-lightweight, zero-physics, ideal Ackermann kinematics
for Webots matching ESP32 micro-ROS v3 protocol & QoS (Humble + Jazzy compatible).

Subscriptions (RELIABLE QoS):
  - /servo        (std_msgs/msg/Int8)   : [-6..6] (-6 = Left, +6 = Right, 0 = center)
  - /motor_cmd    (std_msgs/msg/String) : 's <rpm>', 'c <cm> [rpm]', 'm <deg> [rpm]',
                                          'p <pwm>', 'u <cm>', 'x', 'r'
  - /LEDs         (std_msgs/msg/Int8)   : 0..7

Publications:
  - /camera_raw   (sensor_msgs/msg/Image) : bgr8
  - /motor_status (std_msgs/msg/Int8, BEST_EFFORT)  : 0=IDLE, 1=RUNNING, 2=OBSTACLE_HOLD (on change + 5 Hz)
  - /ultrasonic   (std_msgs/msg/Int16, BEST_EFFORT) : front clearance cm (2..400, ~16.6 Hz)
"""

import math
import os
import sys

# Auto-bootstrap ROS 2 environment if Webots was launched from desktop without sourcing ROS 2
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

import numpy as np
from controller import Supervisor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Int16, Int8, String

try:
    from cv_bridge import CvBridge
    HAS_CV_BRIDGE = True
except ImportError:
    HAS_CV_BRIDGE = False


def _rotate_axis_angle_z(rot: list[float], d_yaw: float) -> list[float]:
    """Rotate a Webots SFRotation [ax, ay, az, angle] around the world +Z axis."""
    ax, ay, az, angle = rot
    n = math.sqrt(ax * ax + ay * ay + az * az)
    if n < 1e-9:
        ax, ay, az, angle = 0.0, 0.0, 1.0, 0.0
    else:
        ax, ay, az = ax / n, ay / n, az / n

    h1 = 0.5 * angle
    s1 = math.sin(h1)
    w1, x1, y1, z1 = math.cos(h1), ax * s1, ay * s1, az * s1

    h2 = 0.5 * d_yaw
    w2, z2 = math.cos(h2), math.sin(h2)

    # Quaternion product q2 * q1 where q2 = (w2, 0, 0, z2)
    w = w2 * w1 - z2 * z1
    x = w2 * x1 - z2 * y1
    y = w2 * y1 + z2 * x1
    z = w2 * z1 + z2 * w1

    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    s = math.sqrt(x * x + y * y + z * z)
    if s < 1e-9:
        return [0.0, 0.0, 1.0, 0.0]
    return [x / s, y / s, z / s, 2.0 * math.atan2(s, w)]


class IdealRCControllerNode(Node):
    """ROS 2 Ideal Kinematic Controller node (ESP32 v3 protocol, zero slip)."""

    WHEELBASE = 1.79          # Scaled 22 cm x 20 cm RC car wheelbase (m)
    MAX_STEERING_ANGLE = 0.5  # radians (~28.6 deg)
    MAX_KMH = 50.0            # km/h at 500 RPM
    MAX_SPEED_MS = MAX_KMH / 3.6
    MAX_RPM = 500.0
    CM_PER_DEGREE = 0.026907  # Matches ESP32 v3 calibrated encoder ratio
    WORLD_SCALE = 8.45        # Real 7x6m mat -> Webots 60x50m mat scale factor

    def __init__(self, supervisor: Supervisor):
        super().__init__("webots_ideal_rc_controller")

        self.supervisor = supervisor
        self.basic_time_step = int(self.supervisor.getBasicTimeStep())
        self.dt = self.basic_time_step / 1000.0
        self.bridge = CvBridge() if HAS_CV_BRIDGE else None

        # Self pose fields for ideal kinematic updates
        self.self_node = self.supervisor.getSelf()
        self.trans_field = self.self_node.getField("translation")
        self.rot_field = self.self_node.getField("rotation")

        # Root Viewpoint fields for synchronized chase camera (translation + yaw rotation)
        self.vp_pos_field = None
        self.vp_rot_field = None
        root_children = self.supervisor.getRoot().getField("children")
        for i in range(root_children.getCount()):
            child = root_children.getMFNode(i)
            if child and child.getTypeName() == "Viewpoint":
                self.vp_pos_field = child.getField("position")
                self.vp_rot_field = child.getField("orientation")
                break

        # QoS matching ESP32 v3 & Jetson Humble/Jazzy bridge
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

        # 1. Camera initialization (~31-33 FPS)
        self.camera_sampling_period = max(self.basic_time_step, 30)
        self.camera = self.supervisor.getDevice("camera")
        if self.camera:
            self.camera.enable(self.camera_sampling_period)
            self.cam_width = self.camera.getWidth()
            self.cam_height = self.camera.getHeight()
            self.cam_fov = self.camera.getFov()
            self.get_logger().info(
                f"[Camera] Connected '{self.camera.getName()}': {self.cam_width}x{self.cam_height}, "
                f"FOV={self.cam_fov:.2f} rad, refresh={self.camera_sampling_period} ms"
            )
        else:
            self.cam_width, self.cam_height, self.cam_fov = 640, 360, 1.65
            self.get_logger().warn("[Camera] Warning: Device 'camera' not found on vehicle!")

        # Optional DistanceSensor named 'ultrasonic'
        self.ultrasonic_sensor = self._try_get_device("ultrasonic")
        if self.ultrasonic_sensor:
            self.ultrasonic_sensor.enable(60)

        # Optional LED devices
        self.led_front = self._try_get_device("front_lights")
        self.led_brake = self._try_get_device("brake_lights")
        self.led_left = self._try_get_device("left_indicator")
        self.led_right = self._try_get_device("right_indicator")
        if self.led_front:
            self.led_front.set(1)

        # 2. ROS 2 Publishers
        self.camera_pub = self.create_publisher(Image, "/camera_raw", 10)
        self.status_pub = self.create_publisher(Int8, "/motor_status", qos_telemetry)
        self.ultrasonic_pub = self.create_publisher(Int16, "/ultrasonic", qos_telemetry)

        # 3. ROS 2 Subscribers (RELIABLE QoS matching ESP32 v3)
        self.servo_sub = self.create_subscription(
            Int8, "/servo", self.servo_callback, qos_cmd
        )
        self.motor_cmd_sub = self.create_subscription(
            String, "/motor_cmd", self.motor_cmd_callback, qos_cmd
        )
        self.leds_sub = self.create_subscription(
            Int8, "/LEDs", self.leds_callback, qos_cmd
        )

        # 4. State variables
        self.current_servo_val = 0
        self.steering_angle = 0.0
        self.current_rpm = 0.0
        self.speed_ms = 0.0
        self.is_running = False
        self.obstacle_hold = False
        self.safety_stop_cm = 20
        self.position_active = False
        self.position_remaining_m = 0.0
        self.indicator_mode = 0  # 0=off, 1=left, 2=right, 3=hazard
        self.frame_count = 0
        self.last_status_time = -1.0
        self.last_published_status = -1
        self.last_ultra_time = -1.0
        self.last_camera_time = -1.0

        self.get_logger().info("Ideal kinematic controller ready (ESP32 v3 QoS/protocol, MAX_RPM=500).")

    def _try_get_device(self, name: str):
        try:
            dev = self.supervisor.getDevice(name)
            return dev if dev else None
        except Exception:
            return None

    def servo_callback(self, msg: Int8):
        raw_val = int(msg.data)
        constrained = max(-6, min(6, raw_val))
        self.current_servo_val = constrained
        self.steering_angle = (constrained / 6.0) * self.MAX_STEERING_ANGLE

    def _start_position_cm(self, distance_cm: float, rpm: float):
        speed_mag = abs(rpm)
        if speed_mag < 5.0:
            speed_mag = 60.0
        speed_mag = min(self.MAX_RPM, speed_mag)

        dist_m = abs(distance_cm) * (self.WORLD_SCALE / 100.0)
        if dist_m <= 1e-4:
            self.stop_motor()
            return

        target_rpm = math.copysign(speed_mag, distance_cm if distance_cm != 0 else 1.0)
        self.position_active = True
        self.position_remaining_m = dist_m
        self.set_motor_rpm(target_rpm, keep_position=True)

    def motor_cmd_callback(self, msg: String):
        cmd_text = msg.data.strip()
        if not cmd_text:
            return
        cmd = cmd_text[0]
        parts = cmd_text.split()

        if cmd == "s":
            if len(parts) >= 2:
                try:
                    self.set_motor_rpm(float(parts[1]))
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid speed format: '{cmd_text}'")
            else:
                self.stop_motor()
        elif cmd == "c":
            if len(parts) >= 2:
                try:
                    dist_cm = float(parts[1])
                    rpm = float(parts[2]) if len(parts) >= 3 else 60.0
                    self._start_position_cm(dist_cm, rpm)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'c' format: '{cmd_text}'")
        elif cmd == "m":
            if len(parts) >= 2:
                try:
                    deg = float(parts[1])
                    rpm = float(parts[2]) if len(parts) >= 3 else 60.0
                    self._start_position_cm(deg * self.CM_PER_DEGREE, rpm)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'm' format: '{cmd_text}'")
        elif cmd == "p":
            if len(parts) >= 2:
                try:
                    pwm = max(-255.0, min(255.0, float(parts[1])))
                    if abs(pwm) < 1.0:
                        self.stop_motor()
                    else:
                        self.set_motor_rpm((pwm / 255.0) * self.MAX_RPM)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'p' format: '{cmd_text}'")
            else:
                self.stop_motor()
        elif cmd == "u":
            if len(parts) >= 2:
                try:
                    cm = int(round(float(parts[1])))
                    self.safety_stop_cm = 0 if cm <= 0 else min(150, cm)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'u' format: '{cmd_text}'")
        elif cmd in ("x", "r"):
            self.stop_motor()
            if cmd == "x" and self.led_brake:
                self.led_brake.set(1)

    def leds_callback(self, msg: Int8):
        val = int(msg.data)
        if val in (0, 1, 2, 3):
            self.indicator_mode = val
            self._update_indicators(self.supervisor.getTime())
        elif val == 4 and self.led_front:
            self.led_front.set(1)
        elif val == 5 and self.led_front:
            self.led_front.set(0)
        elif val == 6 and self.led_brake:
            self.led_brake.set(1)
        elif val == 7 and self.led_brake:
            self.led_brake.set(0)

    def set_motor_rpm(self, rpm: float, keep_position: bool = False):
        if not keep_position:
            self.position_active = False
            self.position_remaining_m = 0.0

        clamped = max(-self.MAX_RPM, min(self.MAX_RPM, rpm))
        self.current_rpm = clamped
        if abs(clamped) < 1.0:
            self.stop_motor()
            return
        if self.led_brake:
            self.led_brake.set(0)
        self.speed_ms = (clamped / self.MAX_RPM) * self.MAX_SPEED_MS
        self.is_running = True

    def stop_motor(self):
        self.current_rpm = 0.0
        self.speed_ms = 0.0
        self.is_running = False
        self.obstacle_hold = False
        self.position_active = False
        self.position_remaining_m = 0.0

    def _update_indicators(self, sim_time: float):
        blink = int(sim_time * 2.0) % 2 == 0
        if self.led_left:
            self.led_left.set(1 if (self.indicator_mode in (1, 3) and blink) else 0)
        if self.led_right:
            self.led_right.set(1 if (self.indicator_mode in (2, 3) and blink) else 0)

    def _read_ultrasonic_cm(self) -> int:
        if self.ultrasonic_sensor:
            val = self.ultrasonic_sensor.getValue()
            if math.isfinite(val) and val > 0:
                cm = int(round((val / self.WORLD_SCALE) * 100.0))
                return max(2, min(400, cm))
            return -1
        return 400

    def step_kinematics(self):
        """Advance vehicle pose using exact ideal Ackermann bicycle kinematics (zero slip)."""
        if abs(self.speed_ms) <= 1e-6:
            return

        if self.speed_ms > 0.0 and self.safety_stop_cm > 0:
            dist_cm = self._read_ultrasonic_cm()
            if 0 < dist_cm < self.safety_stop_cm:
                self.obstacle_hold = True
                if self.led_brake:
                    self.led_brake.set(1)
                return
        self.obstacle_hold = False

        step_dt = self.dt
        if self.position_active:
            step_dist = abs(self.speed_ms) * self.dt
            if step_dist >= self.position_remaining_m:
                step_dt = self.position_remaining_m / abs(self.speed_ms)
                self.position_remaining_m = 0.0
            else:
                self.position_remaining_m -= step_dist

        old_x, old_y, z = self.trans_field.getSFVec3f()
        rx, ry, rz, angle = self.rot_field.getSFRotation()
        yaw = angle if rz >= 0.0 else -angle

        yaw_rate = -(self.speed_ms / self.WHEELBASE) * math.tan(self.steering_angle)
        d_yaw = yaw_rate * step_dt
        mid_yaw = yaw + 0.5 * d_yaw

        new_x = old_x + self.speed_ms * math.cos(mid_yaw) * step_dt
        new_y = old_y + self.speed_ms * math.sin(mid_yaw) * step_dt
        yaw = math.atan2(math.sin(yaw + d_yaw), math.cos(yaw + d_yaw))

        self.trans_field.setSFVec3f([new_x, new_y, z])
        self.rot_field.setSFRotation([0.0, 0.0, 1.0, yaw])

        if self.vp_pos_field and self.vp_rot_field:
            vp_x, vp_y, vp_z = self.vp_pos_field.getSFVec3f()
            ox, oy = vp_x - old_x, vp_y - old_y
            c, s = math.cos(d_yaw), math.sin(d_yaw)
            self.vp_pos_field.setSFVec3f([new_x + c * ox - s * oy, new_y + s * ox + c * oy, vp_z])
            if abs(d_yaw) > 1e-7:
                cur_rot = self.vp_rot_field.getSFRotation()
                self.vp_rot_field.setSFRotation(_rotate_axis_angle_z(cur_rot, d_yaw))

        if self.position_active and self.position_remaining_m <= 1e-5:
            self.stop_motor()
            if self.led_brake:
                self.led_brake.set(1)

    def publish_frame(self):
        if not self.camera:
            return

        sim_time = self.supervisor.getTime()
        if (
            self.last_camera_time >= 0.0
            and (sim_time - self.last_camera_time) < (self.camera_sampling_period / 1000.0) - 1e-4
        ):
            return
        self.last_camera_time = sim_time

        raw_img = self.camera.getImage()
        if not raw_img:
            return

        now = self.get_clock().now().to_msg()
        img_np = np.frombuffer(raw_img, dtype=np.uint8).reshape(
            (self.cam_height, self.cam_width, 4)
        )
        bgr_frame = img_np[:, :, :3]

        if self.bridge:
            msg = self.bridge.cv2_to_imgmsg(bgr_frame, encoding="bgr8")
            msg.header.stamp = now
            msg.header.frame_id = "camera_link"
        else:
            msg = Image()
            msg.header.stamp = now
            msg.header.frame_id = "camera_link"
            msg.height = self.cam_height
            msg.width = self.cam_width
            msg.encoding = "bgr8"
            msg.is_bigendian = 0
            msg.step = self.cam_width * 3
            msg.data = bgr_frame.tobytes()

        self.camera_pub.publish(msg)
        self.frame_count += 1
        if self.frame_count == 1 or self.frame_count % 200 == 0:
            self.get_logger().info(f"[Camera] Published frame #{self.frame_count} on /camera_raw")

    def publish_telemetry(self):
        sim_time = self.supervisor.getTime()
        self._update_indicators(sim_time)

        status_code = 2 if self.obstacle_hold else (1 if self.is_running else 0)
        if status_code != self.last_published_status or (sim_time - self.last_status_time) >= 0.2:
            self.last_status_time = sim_time
            self.last_published_status = status_code
            self.status_pub.publish(Int8(data=status_code))

        if (sim_time - self.last_ultra_time) >= 0.06:
            self.last_ultra_time = sim_time
            self.ultrasonic_pub.publish(Int16(data=self._read_ultrasonic_cm()))


def main(args=None):
    rclpy.init(args=args)

    supervisor = Supervisor()
    node = IdealRCControllerNode(supervisor)

    try:
        while supervisor.step(node.basic_time_step) != -1 and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            node.step_kinematics()
            node.publish_frame()
            node.publish_telemetry()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Shutting down IdealRCControllerNode...")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
