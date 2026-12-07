#!/usr/bin/env python3
"""
Lightweight automatic Red/Green traffic light controller for Webots.

controllerArgs: [green_sec, red_sec, offset_sec]
Default: 30 s Green, 30 s Red, 0 s offset.
"""

import sys
from controller import Robot


def main():
    robot = Robot()
    basic_step = max(1, int(robot.getBasicTimeStep()))
    # Step as a multiple of basicTimeStep around ~200 ms (~5 Hz) for near-zero CPU
    step_ms = max(basic_step, ((200 + basic_step - 1) // basic_step) * basic_step)

    green_sec = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    red_sec = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
    offset_sec = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    cycle_sec = max(0.1, green_sec + red_sec)

    red_led = robot.getDevice("red_led")
    green_led = robot.getDevice("green_led")

    last_green = None
    while robot.step(step_ms) != -1:
        phase = (robot.getTime() + offset_sec) % cycle_sec
        is_green = phase < green_sec
        if is_green != last_green:
            last_green = is_green
            if green_led:
                green_led.set(1 if is_green else 0)
            if red_led:
                red_led.set(0 if is_green else 1)


if __name__ == "__main__":
    main()
