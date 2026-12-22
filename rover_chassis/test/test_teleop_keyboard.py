#!/usr/bin/env python3
"""Hold-to-drive checks for the keyboard teleop."""

import importlib.util
import os
import unittest

import rclpy


SCRIPT = os.path.join(os.path.dirname(__file__), '..', 'scripts', 'teleop_keyboard.py')


def load_teleop():
    spec = importlib.util.spec_from_file_location('teleop_keyboard', SCRIPT)
    if spec is None or spec.loader is None:
        raise RuntimeError('failed to load teleop_keyboard.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class KeyHoldTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.teleop = load_teleop()

    def test_first_press_stays_held_through_repeat_delay(self):
        hold = self.teleop.KeyHold()
        self.assertTrue(hold.note_drive_key('i', 1.0))
        self.assertTrue(hold.still_held(1.0 + self.teleop.HOLD_REPEAT_DELAY_S))
        self.assertFalse(hold.still_held(1.0 + self.teleop.HOLD_REPEAT_DELAY_S + 0.01))

    def test_repeat_shortens_the_release_gap(self):
        hold = self.teleop.KeyHold()
        self.assertTrue(hold.note_drive_key('i', 1.0))
        self.assertTrue(hold.note_drive_key('i', 1.2))
        self.assertTrue(hold.saw_repeat)
        self.assertTrue(hold.still_held(1.2 + self.teleop.HOLD_REPEAT_GAP_S))
        self.assertFalse(hold.still_held(1.2 + self.teleop.HOLD_REPEAT_GAP_S + 0.01))


class TeleopTickTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.teleop = load_teleop()
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self):
        self.node = self.teleop.TeleopKeyboard()
        self.cmd = FakePublisher()
        self.mode = FakePublisher()
        self.node._pub = self.cmd
        self.node._mode_pub = self.mode

    def tearDown(self):
        self.node.destroy_node()

    def test_idle_tick_publishes_nothing(self):
        self.assertTrue(self.node.tick('', 1.0))
        self.assertEqual(self.cmd.messages, [])
        self.assertEqual(self.mode.messages, [])

    def test_held_drive_key_publishes_motion(self):
        self.assertTrue(self.node.tick('i', 1.0))
        self.assertEqual(len(self.cmd.messages), 1)
        self.assertGreater(self.cmd.messages[0].twist.linear.x, 0.0)

    def test_release_publishes_stop_then_goes_silent(self):
        self.assertTrue(self.node.tick('i', 1.0))
        release_s = 1.0 + self.teleop.HOLD_REPEAT_DELAY_S + 0.01
        self.assertTrue(self.node.tick('', release_s))
        self.assertEqual(self.cmd.messages[-1].twist.linear.x, 0.0)
        self.assertEqual(self.cmd.messages[-1].twist.angular.z, 0.0)
        silent_s = release_s + self.teleop.STOP_BURST_S + 0.01
        before = len(self.cmd.messages)
        self.assertTrue(self.node.tick('', silent_s))
        self.assertEqual(len(self.cmd.messages), before)

    def test_stop_key_clears_latched_command(self):
        self.assertTrue(self.node.tick('j', 1.0))
        self.assertTrue(self.node.tick('k', 1.05))
        self.assertEqual(self.node._linear, 0.0)
        self.assertEqual(self.node._angular, 0.0)
        self.assertEqual(self.cmd.messages[-1].twist.angular.z, 0.0)


if __name__ == '__main__':
    unittest.main()
