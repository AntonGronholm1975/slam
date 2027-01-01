#!/usr/bin/env python3
"""Drives a two-wheeled robot with the commands of `slam navigate`.

    build/bin/slam navigate --map maps/home --to kitchen --camera 0 | examples/robot/motor_bridge.py

Replace set_wheels() with the code for your motor controller.
"""
import json
import queue
import sys
import threading

WHEEL_DISTANCE = 0.15  # metres between the left and right wheel
WATCHDOG = 0.3  # stop if no command arrives for this many seconds


def set_wheels(left, right):
    """Speed of each wheel in m/s, forward is positive."""
    print(f"left {left:+.3f}  right {right:+.3f}", flush=True)


def read_commands(commands):
    try:
        for line in sys.stdin:
            commands.put(json.loads(line))
    finally:
        commands.put(None)


def main():
    commands = queue.Queue()
    threading.Thread(target=read_commands, args=(commands,), daemon=True).start()
    try:
        while True:
            try:
                command = commands.get(timeout=WATCHDOG)
            except queue.Empty:
                set_wheels(0, 0)
                continue
            if command is None:
                break
            turn = command["angular"] * WHEEL_DISTANCE / 2
            set_wheels(command["linear"] - turn, command["linear"] + turn)
    finally:
        set_wheels(0, 0)


if __name__ == "__main__":
    main()
