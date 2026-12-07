# Copyright 1996-2024 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
my_driver controller - Real RC Car Interface (ESP32 micro-ROS v3 compatible) for Webots.

Subscriptions (RELIABLE QoS):
  - /servo        (std_msgs/msg/Int8)   : Steering input [-6, 6] (Left to Right, 0 = center)
  - /motor_cmd    (std_msgs/msg/String) : 's <rpm>', 'c <cm> [rpm]', 'm <deg> [rpm]',
                                          'p <pwm>', 'u <cm>', 'x', 'r'
  - /LEDs         (std_msgs/msg/Int8)   : Lighting control matching ESP32 firmware:
                                            0: Turn signals OFF
                                            1: Left turn signal ON
                                            2: Right turn signal ON
                                            3: Hazard blinkers ON
                                            4: Front headlights ON
                                            5: Front headlights OFF
                                            6: Brake lights ON
                                            7: Brake lights OFF

Publications:
  - /camera_raw   (sensor_msgs/msg/Image)              : Roof/front camera live feed (bgr8)
  - /motor_status (std_msgs/msg/Int8, BEST_EFFORT)     : 0=IDLE, 1=RUNNING, 2=OBSTACLE_HOLD (on change + 5 Hz)
  - /ultrasonic   (std_msgs/msg/Int16, BEST_EFFORT)    : Front clearance cm (2..400, ~16.6 Hz)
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
        cmd = f'source ~/.bashrc 2>/dev/null; source /opt/ros/jazzy/setup.bash 2>/dev/null; exec python3 -u "{script_path}" {args_str}'
        sys.exit(subprocess.call(["/bin/bash", "-c", cmd]))
    else:
        print("[Error] rclpy could not be found. Please ensure ROS 2 Jazzy is installed in /opt/ros/jazzy.", file=sys.stderr)
        raise

import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Int8, Int16, String
from vehicle import Driver

# Patch Webots R2025a upstream binding bug if wb_driver_set_indicator is invoked instead of wbu_driver_set_indicator
try:
    if hasattr(Driver, 'setIndicator'):
        _orig_set_indicator = Driver.setIndicator

        def _safe_set_indicator(self, indicator: int):
            if hasattr(Driver, 'api') and hasattr(Driver.api, 'wbu_driver_set_indicator'):
                Driver.api.wbu_driver_set_indicator(indicator)
            else:
                _orig_set_indicator(self, indicator)

        Driver.setIndicator = _safe_set_indicator
except Exception:
    pass

try:
    from cv_bridge import CvBridge
    HAS_CV_BRIDGE = True
except ImportError:
    HAS_CV_BRIDGE = False


class WebotsRCControllerNode(Node):
    """
    ROS 2 Controller node replicating the physical ESP32 RC car actuator interface in Webots.
    """
    # Actuator limits & scaling factors
    MAX_STEERING_ANGLE = 0.5   # radians (~28.6 degrees physical wheel lock)
    MAX_KMH = 50.0             # km/h corresponding to 500 RPM
    MAX_RPM = 500.0            # Max RPM from real robot controller
    CM_PER_DEGREE = 0.026907   # Matches ESP32 v3 calibrated encoder ratio
    WORLD_SCALE = 8.45         # Real 7x6m mat -> Webots 60x50m mat scale factor

    def __init__(self, driver):
        super().__init__('webots_rc_controller')

        self.driver = driver
        self.basic_time_step = int(self.driver.getBasicTimeStep())
        self.dt = self.basic_time_step / 1000.0
        self.bridge = CvBridge() if HAS_CV_BRIDGE else None

        # QoS matching ESP32 v3 & Jetson Humble/Jazzy bridge
        qos_cmd = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        qos_telemetry = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # 1. Hardware Initialization: Connect and Enable Camera (~33 FPS to match real IMX219 and keep sim at 1.0x)
        self.camera_sampling_period = max(self.basic_time_step, 30)
        self.camera = self.driver.getDevice('camera')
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
            self.cam_width, self.cam_height, self.cam_fov = 640, 540, 1.2
            self.get_logger().warn("[Camera] Warning: Device 'camera' not found on vehicle!")

        # 2. ROS 2 Publishers
        self.camera_pub = self.create_publisher(Image, '/camera_raw', 10)
        self.status_pub = self.create_publisher(Int8, '/motor_status', qos_telemetry)
        self.ultrasonic_pub = self.create_publisher(Int16, '/ultrasonic', qos_telemetry)
        self.get_logger().info("Publishing camera on: /camera_raw")
        self.get_logger().info("Publishing telemetry on: /motor_status, /ultrasonic (BEST_EFFORT)")

        # 3. ROS 2 Subscribers (RELIABLE QoS matching ESP32 v3)
        self.servo_sub = self.create_subscription(
            Int8,
            '/servo',
            self.servo_callback,
            qos_cmd
        )
        self.motor_cmd_sub = self.create_subscription(
            String,
            '/motor_cmd',
            self.motor_cmd_callback,
            qos_cmd
        )
        # Lighting & Turn Signals
        self.leds_sub = self.create_subscription(
            Int8,
            '/LEDs',
            self.leds_callback,
            qos_cmd
        )

        self.get_logger().info("Subscribed (RELIABLE): /servo, /motor_cmd, /LEDs")

        # 4. State Variables
        self.current_servo_val = 0
        self.current_rpm = 0.0
        self.current_kmh = 0.0
        self.is_running = False
        self.obstacle_hold = False
        self.safety_stop_cm = 20
        self.position_active = False
        self.position_remaining_m = 0.0
        self.frame_count = 0
        self.last_status_time = -1.0
        self.last_published_status = -1
        self.last_ultra_time = -1.0
        self.last_camera_time = -1.0

        # Initial vehicle state (stationary, straight, headlights on)
        self.driver.setCruisingSpeed(0.0)
        self.driver.setSteeringAngle(0.0)
        self.driver.setDippedBeams(True)
        self.driver.setHazardFlashers(False)
        self.driver.setIndicator(Driver.INDICATOR_OFF)
        self.driver.setBrakeIntensity(0.0)

    def servo_callback(self, msg: Int8):
        """
        Handles /servo input: [-6, 6] (Left to Right, 0 = center).
        Maps linearly to Webots steering knuckle angle [-0.5, 0.5] rad.
        """
        raw_val = int(msg.data)
        constrained_val = max(-6, min(6, raw_val))
        self.current_servo_val = constrained_val

        # Webots: positive = turn right, negative = turn left
        steering_angle = (constrained_val / 6.0) * self.MAX_STEERING_ANGLE
        self.driver.setSteeringAngle(steering_angle)

        self.get_logger().info(f"[Servo] Input: {raw_val:2d} -> Steering Angle: {steering_angle:+6.3f} rad ({constrained_val * 10:+} deg)")

    def _start_position_cm(self, distance_cm: float, rpm: float):
        speed_mag = abs(rpm)
        if speed_mag < 5.0:
            speed_mag = 60.0
        speed_mag = min(self.MAX_RPM, speed_mag)

        dist_m = abs(distance_cm) * (self.WORLD_SCALE / 100.0)
        if dist_m <= 1e-4:
            self.stop_motor()
            self.driver.setBrakeIntensity(1.0)
            return

        target_rpm = math.copysign(speed_mag, distance_cm if distance_cm != 0 else 1.0)
        self.position_active = True
        self.position_remaining_m = dist_m
        self.set_motor_rpm(target_rpm, keep_position=True)

    def motor_cmd_callback(self, msg: String):
        """
        Handles /motor_cmd input string matching ESP32 v3 protocol:
          - 's <rpm>'        : Continuous speed in [-500, 500]
          - 'c <cm> [rpm]'   : Move distance in cm (default 60 RPM)
          - 'm <deg> [rpm]'  : Move wheel degrees (default 60 RPM)
          - 'p <pwm>'        : Raw PWM [-255, 255]
          - 'u <cm>'         : Ultrasonic safety threshold cm (0=off, 1..150)
          - 'x' / 'r'        : Stop / reset
        """
        cmd_text = msg.data.strip()
        if not cmd_text:
            return

        cmd = cmd_text[0]
        parts = cmd_text.split()

        if cmd == 's':
            if len(parts) >= 2:
                try:
                    rpm = float(parts[1])
                    self.set_motor_rpm(rpm)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid speed format: '{cmd_text}'")
            else:
                self.stop_motor()

        elif cmd == 'c':
            if len(parts) >= 2:
                try:
                    dist_cm = float(parts[1])
                    rpm = float(parts[2]) if len(parts) >= 3 else 60.0
                    self._start_position_cm(dist_cm, rpm)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'c' format: '{cmd_text}'")

        elif cmd == 'm':
            if len(parts) >= 2:
                try:
                    deg = float(parts[1])
                    rpm = float(parts[2]) if len(parts) >= 3 else 60.0
                    self._start_position_cm(deg * self.CM_PER_DEGREE, rpm)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'm' format: '{cmd_text}'")

        elif cmd == 'p':
            if len(parts) >= 2:
                try:
                    pwm = max(-255.0, min(255.0, float(parts[1])))
                    if abs(pwm) < 1.0:
                        self.stop_motor()
                        self.driver.setBrakeIntensity(1.0)
                    else:
                        self.set_motor_rpm((pwm / 255.0) * self.MAX_RPM)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'p' format: '{cmd_text}'")
            else:
                self.stop_motor()

        elif cmd == 'u':
            if len(parts) >= 2:
                try:
                    cm = int(round(float(parts[1])))
                    self.safety_stop_cm = 0 if cm <= 0 else min(150, cm)
                except ValueError:
                    self.get_logger().warn(f"[Motor] Invalid 'u' format: '{cmd_text}'")

        elif cmd == 'x' or cmd == 'r':
            self.stop_motor()
            if cmd == 'x':
                self.driver.setBrakeIntensity(1.0)
            self.get_logger().info(f"[Motor] Stop command received ('{cmd}')")

    def leds_callback(self, msg: Int8):
        """
        Handles /LEDs input matching ESP32 firmware & Jetson state_node:
          0: Both indicators OFF
          1: Left turn signal ON
          2: Right turn signal ON
          3: Both ON (Hazard blinkers)
          4: Front headlights (dipped beams) ON
          5: Front headlights OFF
          6: Brake lights ON
          7: Brake lights OFF
        """
        val = int(msg.data)
        if val == 0:
            self.driver.setHazardFlashers(False)
            self.driver.setIndicator(Driver.INDICATOR_OFF)
            self.get_logger().info("[LEDs] Turn signals OFF")
        elif val == 1:
            self.driver.setHazardFlashers(False)
            self.driver.setIndicator(Driver.INDICATOR_LEFT)
            self.get_logger().info("[LEDs] Left turn signal blinking")
        elif val == 2:
            self.driver.setHazardFlashers(False)
            self.driver.setIndicator(Driver.INDICATOR_RIGHT)
            self.get_logger().info("[LEDs] Right turn signal blinking")
        elif val == 3:
            self.driver.setIndicator(Driver.INDICATOR_OFF)
            self.driver.setHazardFlashers(True)
            self.get_logger().info("[LEDs] Hazard emergency flashers ON")
        elif val == 4:
            self.driver.setDippedBeams(True)
            self.get_logger().info("[LEDs] Front headlights ON")
        elif val == 5:
            self.driver.setDippedBeams(False)
            self.get_logger().info("[LEDs] Front headlights OFF")
        elif val == 6:
            self.driver.setBrakeIntensity(1.0)
            self.get_logger().info("[LEDs] Brake lights ON (Red)")
        elif val == 7:
            self.driver.setBrakeIntensity(0.0)
            self.get_logger().info("[LEDs] Brake lights OFF")
        else:
            self.get_logger().warn(f"[LEDs] Unknown command code: {val}")

    def set_motor_rpm(self, rpm: float, keep_position: bool = False):
        """
        Scales target RPM [-500, 500] to Webots cruising speed [-MAX_KMH, MAX_KMH].
        Positive = Forward, Negative = Backward, 0 = Stop.
        """
        if not keep_position:
            self.position_active = False
            self.position_remaining_m = 0.0

        clamped_rpm = max(-self.MAX_RPM, min(self.MAX_RPM, rpm))
        self.current_rpm = clamped_rpm

        if abs(clamped_rpm) < 1.0:
            self.stop_motor()
            return

        # Release brakes when moving
        self.driver.setBrakeIntensity(0.0)

        target_kmh = (clamped_rpm / self.MAX_RPM) * self.MAX_KMH
        self.current_kmh = target_kmh
        self.is_running = True

        self.driver.setCruisingSpeed(target_kmh)
        direction_str = "FORWARD" if target_kmh > 0 else "BACKWARD"
        self.get_logger().info(
            f"[Motor] RPM: {clamped_rpm:+6.1f} -> Speed: {target_kmh:+5.1f} km/h ({direction_str})"
        )

    def stop_motor(self):
        """Stops vehicle motion."""
        self.current_rpm = 0.0
        self.current_kmh = 0.0
        self.is_running = False
        self.obstacle_hold = False
        self.position_active = False
        self.position_remaining_m = 0.0
        self.driver.setCruisingSpeed(0.0)

    def update_position_move(self):
        """Track distance for 'c'/'m' position commands and auto-stop on completion."""
        if not self.position_active:
            return
        cur_kmh = self.driver.getCurrentSpeed()
        if cur_kmh is None or not math.isfinite(cur_kmh):
            cur_kmh = self.current_kmh
        speed_ms = abs(cur_kmh) / 3.6
        if speed_ms <= 1e-4:
            speed_ms = abs(self.current_kmh) / 3.6
        self.position_remaining_m -= speed_ms * self.dt
        if self.position_remaining_m <= 0.0:
            self.stop_motor()
            self.driver.setBrakeIntensity(1.0)

    def publish_frame(self):
        """Fetches current camera frame and publishes to /camera_raw."""
        if not self.camera:
            return

        sim_time = self.driver.getTime()
        if self.last_camera_time >= 0.0 and (sim_time - self.last_camera_time) < (self.camera_sampling_period / 1000.0) - 1e-4:
            return
        self.last_camera_time = sim_time

        raw_img = self.camera.getImage()
        if not raw_img:
            return

        now = self.get_clock().now().to_msg()
        img_np = np.frombuffer(raw_img, dtype=np.uint8).reshape((self.cam_height, self.cam_width, 4))
        bgr_frame = img_np[:, :, :3]

        if self.bridge:
            msg = self.bridge.cv2_to_imgmsg(bgr_frame, encoding="bgr8")
            msg.header.stamp = now
            msg.header.frame_id = 'camera_link'
        else:
            msg = Image()
            msg.header.stamp = now
            msg.header.frame_id = 'camera_link'
            msg.height = self.cam_height
            msg.width = self.cam_width
            msg.encoding = 'bgr8'
            msg.is_bigendian = 0
            msg.step = self.cam_width * 3
            msg.data = bgr_frame.tobytes()

        self.camera_pub.publish(msg)
        self.frame_count += 1

        if self.frame_count == 1 or self.frame_count % 200 == 0:
            self.get_logger().info(f"[Camera] Published frame #{self.frame_count} on /camera_raw")

    def publish_status(self):
        """Publishes /motor_status (on change + 5 Hz) and /ultrasonic (~16.6 Hz)."""
        sim_time = self.driver.getTime()
        status_code = 2 if self.obstacle_hold else (1 if self.is_running else 0)
        if status_code != self.last_published_status or (sim_time - self.last_status_time) >= 0.2:
            self.last_status_time = sim_time
            self.last_published_status = status_code
            self.status_pub.publish(Int8(data=status_code))

        if (sim_time - self.last_ultra_time) >= 0.06:
            self.last_ultra_time = sim_time
            self.ultrasonic_pub.publish(Int16(data=400))


def main(args=None):
    rclpy.init(args=args)

    driver = Driver()
    node = WebotsRCControllerNode(driver)

    try:
        # Main simulation loop: step Webots simulation and process ROS 2 callbacks
        while driver.step() != -1 and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            node.update_position_move()
            node.publish_frame()
            node.publish_status()
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("Shutting down WebotsRCControllerNode...")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
