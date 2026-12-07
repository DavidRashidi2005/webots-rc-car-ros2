# `my_driver` Controller (ESP32 micro-ROS v3 Compatible)

Webots `vehicle.Driver` controller bridging the ODE-physics `RangeRoverSportSVR` vehicle to ROS 2 (`/servo`, `/motor_cmd`, `/LEDs`, `/camera_raw`, `/motor_status`, `/ultrasonic`).

## Topics & QoS

| Topic | Type | Direction | QoS | Details |
|---|---|---|---|---|
| `/servo` | `std_msgs/msg/Int8` | Sub | `RELIABLE` | `[-6, 6]` mapped linearly to `[-0.5, 0.5]` rad steering |
| `/motor_cmd` | `std_msgs/msg/String` | Sub | `RELIABLE` | `s <rpm>` (`[-500, 500]` -> `[-50, 50]` km/h), `c <cm> [rpm]`, `m <deg> [rpm]`, `p <pwm>`, `u <cm>`, `x`, `r` |
| `/LEDs` | `std_msgs/msg/Int8` | Sub | `RELIABLE` | `0..3` turn/hazard signals, `4/5` headlights, `6/7` brake lights |
| `/camera_raw` | `sensor_msgs/msg/Image` | Pub | `RELIABLE` | `bgr8` (`frame_id: camera_link`), ~33 FPS (`30 ms` period) |
| `/motor_status` | `std_msgs/msg/Int8` | Pub | `BEST_EFFORT` | `0`: IDLE, `1`: RUNNING, `2`: OBSTACLE_HOLD (on change + 5 Hz) |
| `/ultrasonic` | `std_msgs/msg/Int16` | Pub | `BEST_EFFORT` | Front clearance cm (`400` when clear, ~16.6 Hz) |

## Quick CLI Test
```bash
ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'c 100 120'}"
ros2 topic echo --qos-reliability best_effort /motor_status
```
