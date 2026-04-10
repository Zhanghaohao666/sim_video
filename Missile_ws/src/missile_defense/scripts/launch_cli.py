#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
launch_cli.py
=============
Interactive command-line interface for the Missile Defense simulation.

Usage
-----
  # Run interactively:
  rosrun missile_defense launch_cli.py

  # Or launch a salvo directly:
  rosrun missile_defense launch_cli.py --count 3 --interval 2.0 --height 55

  # Or use rostopic directly:
  rostopic pub /launch_ballistic std_msgs/String '{"height": 60.0}' --once
"""

import argparse
import json
import sys
import time
import threading
import random

import rospy
from std_msgs.msg import String, Int32


class LaunchCLI:

    BANNER = r"""
 ╔══════════════════════════════════════════════════════════╗
 ║       3-D MISSILE DEFENSE SIMULATION  –  ROS1 / Gazebo   ║
 ╚══════════════════════════════════════════════════════════╝
  Launcher position : X = -80 m  (left / west)
  Enemy spawn       : X = +90 m  (right / east)
  Radar radius      : 100 m around launcher

  Commands:
    <Enter>          Launch 1 missile at random height
    h <meters>       Launch at specific height  (e.g.  h 55)
    s <n> <secs>     Salvo: n missiles, interval secs  (e.g.  s 4 2)
    r                Random salvo  (3–6 missiles, 1–3 s apart)
    q                Quit
"""

    def __init__(self):
        rospy.init_node('launch_cli', anonymous=True)

        self._pub = rospy.Publisher(
            '/launch_ballistic', String, queue_size=20)

        # Listen for intercept / miss counts to display live stats
        self._intercepts = 0
        self._misses     = 0
        rospy.Subscriber('/defense/intercept_count', Int32, self._cb_intercept)
        rospy.Subscriber('/defense/miss_count',      Int32, self._cb_miss)

        rospy.loginfo("[LaunchCLI] Connected. Ready to fire.")
        time.sleep(0.5)   # let publisher register

    def _cb_intercept(self, msg):
        self._intercepts = msg.data

    def _cb_miss(self, msg):
        self._misses = msg.data

    def _launch(self, height=None):
        if height is None:
            height = random.uniform(35.0, 80.0)
        height = max(10.0, min(float(height), 90.0))
        payload = json.dumps({'height': round(height, 1)})
        self._pub.publish(String(data=payload))
        print(f"  ✈  Launched ballistic missile | height = {height:.1f} m")

    def _salvo(self, count, interval):
        def _fire():
            for i in range(int(count)):
                if rospy.is_shutdown():
                    break
                self._launch()
                if i < count - 1:
                    time.sleep(float(interval))
        t = threading.Thread(target=_fire, daemon=True)
        t.start()

    def _stats(self):
        return (f"  📊  Intercepted: {self._intercepts}  |  "
                f"Missed: {self._misses}")

    def run_interactive(self):
        print(self.BANNER)
        while not rospy.is_shutdown():
            try:
                line = input(f"\n{self._stats()}\n> ").strip().lower()
            except (EOFError, KeyboardInterrupt):
                print("\n[LaunchCLI] Exiting.")
                break

            if not line:
                self._launch()

            elif line.startswith('h '):
                parts = line.split()
                if len(parts) >= 2:
                    try:
                        h = float(parts[1])
                        self._launch(h)
                    except ValueError:
                        print("  Usage: h <height_in_meters>")

            elif line.startswith('s '):
                parts = line.split()
                if len(parts) >= 3:
                    try:
                        n   = int(parts[1])
                        iv  = float(parts[2])
                        print(f"  Firing salvo: {n} missiles, {iv} s apart…")
                        self._salvo(n, iv)
                    except ValueError:
                        print("  Usage: s <count> <interval_secs>")
                else:
                    print("  Usage: s <count> <interval_secs>")

            elif line == 'r':
                n  = random.randint(3, 6)
                iv = round(random.uniform(1.0, 3.0), 1)
                print(f"  Random salvo: {n} missiles, {iv} s apart…")
                self._salvo(n, iv)

            elif line in ('q', 'quit', 'exit'):
                print("[LaunchCLI] Exiting.")
                break

            else:
                print("  Unknown command. Try Enter, 'h 55', 's 3 2', 'r', 'q'.")


def run_automated(count, interval, height):
    """Non-interactive mode: fire a salvo and exit."""
    rospy.init_node('launch_cli_auto', anonymous=True)
    pub = rospy.Publisher('/launch_ballistic', String, queue_size=20)
    time.sleep(0.5)

    for i in range(count):
        if rospy.is_shutdown():
            break
        h = height if height is not None else random.uniform(35.0, 80.0)
        payload = json.dumps({'height': round(h, 1)})
        pub.publish(String(data=payload))
        print(f"  ✈  [{i+1}/{count}] Launched at height {h:.1f} m")
        if i < count - 1:
            time.sleep(interval)

    print("[LaunchCLI] Salvo complete.")


# ─────────────────────────────────────────────────────────────────────────────
if __name__ == '__main__':
    parser = argparse.ArgumentParser(
        description='Missile Defense Launch CLI')
    parser.add_argument('--count',    type=int,   default=None,
                        help='Number of missiles to launch (auto mode)')
    parser.add_argument('--interval', type=float, default=2.0,
                        help='Seconds between launches in auto mode')
    parser.add_argument('--height',   type=float, default=None,
                        help='Launch height in metres (default: random)')

    args, _ = parser.parse_known_args()

    if args.count is not None:
        # Automated salvo
        run_automated(args.count, args.interval, args.height)
    else:
        # Interactive CLI
        try:
            cli = LaunchCLI()
            cli.run_interactive()
        except rospy.ROSInterruptException:
            pass
