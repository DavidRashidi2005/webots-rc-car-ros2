# Webots Autonomous RC Car Simulation (ROS 2 + ESP32 v3 Compatible)

Webots R2025a simulation suite for a `22 x 20 cm` Ackermann RC car with an IMX219 140-degree 16:9 camera, automatic `30 cm`-scaled intersection traffic lights, a mobile Wi-Fi web controller, and full ROS 2 topic/QoS parity with the physical ESP32 micro-ROS v3 controller (compatible with ROS 2 Humble on Jetson Orin NX and ROS 2 Jazzy).

---

## 1. Map Previews

| Expanded City + Soil Path (`92.44 x 75 m`) | Serpentine Race Track (`60 x 50 m`) |
|---|---|
| ![Expanded City + Soil Path](worlds/textures/city_expanded.png) | ![Serpentine Race Track](worlds/textures/race_track.png) |

---

## 2. Worlds

| World | Controller | Vehicle & Proportions | Map & Features |
|---|---|---|---|
| `worlds/city_expanded_light.wbt` | `ideal_driver` | Ideal RC (`1.79 x 1.63 m`, `22:20` ratio) | `92.44 x 75 m` expanded city mat with extended side roads, continuous top centerline, full-width crosswalk, faded-shoulder dirt/soil path, 22 auto traffic lights, `640x360` planar IMX219 camera |
| `worlds/city_expanded_rangerover.wbt` | `my_driver` | `RangeRoverSportSVR` (`2.71 x 1.64 m`) | `92.44 x 75 m` expanded city mat with ODE vehicle physics, faded-shoulder dirt/soil path, 22 auto traffic lights, `960x540` planar IMX219 camera |
| `worlds/race_light.wbt` | `ideal_driver` | Ideal RC (`1.79 x 1.63 m`, `22:20` ratio) | `60 x 50 m` serpentine race mat, zero physics/slip, `640x360` planar IMX219 camera |
| `worlds/race_rangerover.wbt` | `my_driver` | `RangeRoverSportSVR` (`2.71 x 1.64 m`) | `60 x 50 m` race mat with ODE vehicle physics, `960x540` planar IMX219 camera |

---

## 3. Project Structure

```text
automobile/
├── worlds/
│   ├── city_expanded_light.wbt
│   ├── city_expanded_rangerover.wbt
│   ├── race_light.wbt
│   ├── race_rangerover.wbt
│   └── textures/
│       ├── city_expanded.png
│       └── race_track.png
├── controllers/
│   ├── ideal_driver/
│   │   └── ideal_driver.py
│   ├── my_driver/
│   │   ├── my_driver.py
│   │   └── README.md
│   └── traffic_light/
│       └── traffic_light.py
├── protos/
│   └── TrafficLight30cm.proto
└── web_controller/
    ├── index.html
    ├── server.py
    └── README.md
```

---

## 4. Controllers & Protos

- **`controllers/ideal_driver/ideal_driver.py`**: Zero-physics `Supervisor` controller using ideal Ackermann bicycle kinematics (`WHEELBASE = 1.79 m`, zero tire slip), synchronized chase `Viewpoint`, LEDs, ultrasonic safety stop, and ROS 2 bridge.
- **`controllers/my_driver/my_driver.py`**: `vehicle.Driver` controller for ODE-physics worlds (`RangeRoverSportSVR`). See [`controllers/my_driver/README.md`](controllers/my_driver/README.md).
- **`controllers/traffic_light/traffic_light.py`** + **`protos/TrafficLight30cm.proto`**: Overhead mast-arm traffic lights (`30 s` Green / `30 s` Red) cycling automatically at intersections.
- **`web_controller/`**: Zero-dependency mobile web RC controller (`server.py` + `index.html`) for driving over Wi-Fi on `/servo`, `/motor_cmd`, and `/LEDs`. See [`web_controller/README.md`](web_controller/README.md).

---

## 5. ROS 2 Topics & QoS (ESP32 v3 Parity)

| Topic | Type | Direction (Sim) | QoS | Notes |
|---|---|---|---|---|
| `/servo` | `std_msgs/msg/Int8` | Sub | `RELIABLE` | `[-6, 6]` (`-6` Left, `0` Center, `+6` Right) |
| `/motor_cmd` | `std_msgs/msg/String` | Sub | `RELIABLE` | `s <rpm>` (`[-500, 500]`), `c <cm> [rpm]`, `m <deg> [rpm]`, `p <pwm>`, `u <cm>`, `x`, `r` |
| `/LEDs` | `std_msgs/msg/Int8` | Sub | `RELIABLE` | `0`: signals off, `1`: left, `2`: right, `3`: hazard, `4/5`: headlights on/off, `6/7`: brake on/off |
| `/camera_raw` | `sensor_msgs/msg/Image` | Pub | `RELIABLE` | `bgr8` (`frame_id: camera_link`), ~33 FPS (`30 ms` period) |
| `/motor_status` | `std_msgs/msg/Int8` | Pub | `BEST_EFFORT` | `0`: IDLE, `1`: RUNNING, `2`: OBSTACLE_HOLD (on change + 5 Hz) |
| `/ultrasonic` | `std_msgs/msg/Int16` | Pub | `BEST_EFFORT` | Front clearance in cm (`2..400`, ~16.6 Hz) |

---

## 6. Prerequisites & Quick Start

- **Requirements:** Webots `R2025a`, ROS 2 (`Jazzy` or `Humble`), and `python3`.

1. Open any world in Webots (for example `worlds/city_expanded_light.wbt`).
2. Start the phone web controller from the repository root if you want manual RC control:
   ```bash
   python3 web_controller/server.py
   ```
3. Or test directly via ROS 2 CLI:
   ```bash
   ros2 topic pub --once /servo std_msgs/msg/Int8 "{data: -3}"
   ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 's 180'}"
   ros2 topic pub --once /motor_cmd std_msgs/msg/String "{data: 'x'}"
   ros2 topic echo --qos-reliability best_effort /motor_status
   ```
