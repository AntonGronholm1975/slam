#!/usr/bin/env python3
"""Drives a two-wheeled robot with the commands of `slam navigate`.

    build/bin/slam navigate --map maps/home --to kitchen --camera 0 | examples/robot/motor_bridge.py

Replace set_wheels() with the code for your motor controller.
"""
import json
import sys
import threading
import time

WHEEL_DISTANCE = 0.15  # metres between the left and right wheel
WATCHDOG = 0.3  # stop if the last command is older than this many seconds


def set_wheels(left, right):
    """Speed of each wheel in m/s, forward is positive.

    The wheels must follow within 0.2 s of the command being sent, or within what is given to
    `slam navigate --motor-delay`: walls are only checked for that.
    """
    print(f"left {left:+.3f}  right {right:+.3f}", flush=True)


class LatestCommand:
    """Keeps only the newest command, so that slow motors never work through old ones."""

    def __init__(self):
        self.changed = threading.Condition()
        self.command, self.time, self.ended = None, 0.0, False

    def read(self):
        try:
            for line in sys.stdin:
                command = json.loads(line)
                with self.changed:
                    self.command, self.time = command, time.monotonic()
                    self.changed.notify()
        finally:
            with self.changed:
                self.ended = True
                self.changed.notify()

    def take(self, moving):
        """The next command, or None if the robot must stop."""
        with self.changed:
            left = self.time + WATCHDOG - time.monotonic() if moving else WATCHDOG
            self.changed.wait_for(lambda: self.command or self.ended, timeout=max(0, left))
            command, self.command = self.command, None
            if self.ended or time.monotonic() - self.time >= WATCHDOG:
                return None
            return command


def main():
    latest = LatestCommand()
    threading.Thread(target=latest.read, daemon=True).start()
    moving = False
    try:
        while not latest.ended:
            command = latest.take(moving)
            moving = command is not None
            if moving:
                turn = command["angular"] * WHEEL_DISTANCE / 2
                set_wheels(command["linear"] - turn, command["linear"] + turn)
            else:
                set_wheels(0, 0)
    finally:
        set_wheels(0, 0)


if __name__ == "__main__":
    main()
