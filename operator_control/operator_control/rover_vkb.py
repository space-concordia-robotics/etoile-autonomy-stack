"""
VKB rover teleop for chassis_drive.

Hold D1 to drive. STICK_Y/STICK_Z command forward and yaw. A4 tank-spins,
A3 latches pivot, and the trigger buttons boost. Arm buttons are unused.
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from .chassis_publisher import ChassisCommandPublisher
from .drive_command import (
    BOOST_HIGH,
    BOOST_MILD,
    BOOST_RELEASE_DECAY_S,
    CMD_VEL_TOPIC,
    command_is_finite,
    DRIVE_MODE_TOPIC,
    FRAME_ID,
    JOY_TIMEOUT_S,
    JOY_TOPIC,
    PIVOT_COOLDOWN_S,
    PUBLISH_HZ,
    STOP_BURST_S,
    stop_command,
)
from .joy_input import button_pressed, joy_ready
from .teleop_session import TeleopSession
from .vkb_mapping import (
    DEADMAN_BUTTON,
    map_vkb_drive,
    vkb_boost,
    VKB_MIN_AXES,
    VKB_MIN_BUTTONS,
    VkbDriveState,
)


def _positive(node: Node, name: str, default: float) -> float:
    value = float(node.declare_parameter(name, default).value)
    if value <= 0.0:
        raise ValueError(f'{name} must be positive')
    return value


class RoverVkb(Node):
    def __init__(self) -> None:
        super().__init__('rover_vkb')
        frame_id = str(self.declare_parameter('frame_id', FRAME_ID).value)
        cmd_topic = str(self.declare_parameter('cmd_vel_topic', CMD_VEL_TOPIC).value)
        mode_topic = str(self.declare_parameter('drive_mode_topic', DRIVE_MODE_TOPIC).value)
        joy_topic = str(self.declare_parameter('joy_topic', JOY_TOPIC).value)
        publish_hz = _positive(self, 'publish_hz', PUBLISH_HZ)
        stop_burst_s = float(self.declare_parameter('stop_burst_s', STOP_BURST_S).value)
        joy_timeout_s = _positive(self, 'joy_timeout_s', JOY_TIMEOUT_S)
        boost_decay_s = _positive(self, 'boost_release_decay_s', BOOST_RELEASE_DECAY_S)
        self._boost_mild = _positive(self, 'boost_mild', BOOST_MILD)
        self._boost_high = _positive(self, 'boost_high', BOOST_HIGH)
        self._pivot_cooldown_s = _positive(self, 'pivot_cooldown_s', PIVOT_COOLDOWN_S)
        if stop_burst_s < 0.0:
            raise ValueError('stop_burst_s must be non-negative')
        if self._boost_high < self._boost_mild:
            raise ValueError('boost_high must be at least boost_mild')
        if not frame_id or not cmd_topic or not mode_topic or not joy_topic:
            raise ValueError('frame_id and topic names must be non-empty')

        self._publisher = ChassisCommandPublisher(self, frame_id, cmd_topic, mode_topic)
        self._session = TeleopSession(stop_burst_s, joy_timeout_s, boost_decay_s, self._boost_high)
        self._drive = VkbDriveState()
        self._joy_sub = self.create_subscription(Joy, joy_topic, self._on_joy, 10)
        period_s = 1.0 / publish_hz
        self._timer = self.create_timer(period_s, self._on_tick)
        self.get_logger().info(
            'rover_vkb ready: hold D1 to drive, A4 tank, A3 pivot, triggers boost'
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_stop(self) -> None:
        self._drive.clear_pivot()
        self._publisher.publish(self._session.hold_stop())

    def _on_joy(self, msg: Joy) -> None:
        now_s = self._now_s()
        if not joy_ready(msg.buttons, msg.axes, VKB_MIN_BUTTONS, VKB_MIN_AXES):
            self.get_logger().warning(
                'Joy message unusable (buttons=%s, axes=%s); publishing stop.'
                % (len(msg.buttons), len(msg.axes)),
                throttle_duration_sec=2.0,
            )
            self._session.note_joy(now_s)
            self._publish_stop()
            return

        self._session.note_joy(now_s)
        deadman = button_pressed(msg.buttons, DEADMAN_BUTTON)
        if deadman:
            command = map_vkb_drive(
                msg.buttons,
                msg.axes,
                self._drive,
                now_s,
                self._pivot_cooldown_s,
            )
            if not command_is_finite(command):
                self.get_logger().warning('Non-finite VKB command; publishing stop.')
                self._publish_stop()
                self._session.prev_deadman = True
                return
            boost = vkb_boost(msg.buttons, self._boost_mild, self._boost_high)
            self._session.on_deadman_press(command, boost)
        elif self._session.prev_deadman:
            self._drive.clear_pivot()
            self._publisher.publish(self._session.on_deadman_release(now_s))
        self._session.prev_deadman = deadman

    def _on_tick(self) -> None:
        command = self._session.tick(self._now_s())
        if command is None:
            return
        if self._session.joy_stale:
            self.get_logger().warning(
                '/joy stale; holding stop.',
                throttle_duration_sec=2.0,
            )
            self._drive.clear_pivot()
        if not command_is_finite(command):
            command = stop_command()
        self._publisher.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RoverVkb()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
