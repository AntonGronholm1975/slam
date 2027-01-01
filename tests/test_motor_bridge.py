#!/usr/bin/env python3
"""Tests of the motor example's watchdog."""
import importlib.util
import io
import os
import sys
import time
import unittest
from pathlib import Path

PATH = Path(__file__).resolve().parents[1] / "examples/robot/motor_bridge.py"
spec = importlib.util.spec_from_file_location("motor_bridge", PATH)
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)

COMMAND = '{"linear": 0.1, "angular": 0}\n'


class MotorBridgeTest(unittest.TestCase):
    def run_bridge(self, stdin, motor_delay=0.0):
        """Runs until the input ends and returns (time, left, right) of every wheel command."""
        calls = []

        def set_wheels(left, right):
            calls.append((time.monotonic(), left, right))
            time.sleep(motor_delay)

        original, bridge.set_wheels, sys.stdin = sys.stdin, set_wheels, stdin
        try:
            bridge.main()
        finally:
            sys.stdin = original
        return calls

    def test_slow_motors_do_not_delay_the_stop(self):
        read, write = os.pipe()
        os.write(write, COMMAND.encode())
        start = time.monotonic()
        stopper = bridge.threading.Timer(1.0, os.close, (write,))
        stopper.start()
        with os.fdopen(read) as stdin:
            calls = self.run_bridge(stdin, motor_delay=0.2)
        stopper.join()
        self.assertGreater(calls[0][1], 0)
        stopped = next(when for when, left, right in calls if left == right == 0)
        self.assertLess(stopped - start, bridge.WATCHDOG + 0.1)
        self.assertLess(len(calls), 10)  # does not spin while stopped

    def test_end_of_input_discards_a_pending_command(self):
        latest = bridge.LatestCommand()
        original, sys.stdin = sys.stdin, io.StringIO(COMMAND)
        try:
            latest.read()
        finally:
            sys.stdin = original
        self.assertIsNone(latest.take(moving=False))


if __name__ == "__main__":
    unittest.main()
