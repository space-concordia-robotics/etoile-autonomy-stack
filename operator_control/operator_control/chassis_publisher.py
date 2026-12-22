"""Publish TwistStamped and drive_mode commands for chassis_drive."""

from __future__ import annotations

from geometry_msgs.msg import TwistStamped
from std_msgs.msg import UInt8

from .drive_command import DriveCommand


class ChassisCommandPublisher:
    """Reuse one TwistStamped and one UInt8 so the publish path does not grow."""

    def __init__(self, node, frame_id: str, cmd_topic: str, mode_topic: str) -> None:
        if not frame_id or not cmd_topic or not mode_topic:
            raise ValueError('frame_id, cmd_vel topic, and drive_mode topic must be non-empty')
        self._node = node
        self._cmd_pub = node.create_publisher(TwistStamped, cmd_topic, 10)
        self._mode_pub = node.create_publisher(UInt8, mode_topic, 10)
        self._cmd = TwistStamped()
        self._cmd.header.frame_id = frame_id
        self._mode = UInt8()

    def publish(self, command: DriveCommand) -> None:
        self._cmd.header.stamp = self._node.get_clock().now().to_msg()
        self._cmd.twist.linear.x = command.linear_x
        self._cmd.twist.linear.y = 0.0
        self._cmd.twist.linear.z = 0.0
        self._cmd.twist.angular.x = 0.0
        self._cmd.twist.angular.y = 0.0
        self._cmd.twist.angular.z = command.angular_z
        self._mode.data = int(command.drive_mode)
        self._cmd_pub.publish(self._cmd)
        self._mode_pub.publish(self._mode)
