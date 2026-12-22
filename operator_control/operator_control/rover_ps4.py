"""
PS4 rover teleop for chassis_drive.

Hold L1 to drive. The left stick commands forward and yaw. R1 and R2 boost.
Host YAML selects the PC or Jetson button map; layout_file overrides it.
"""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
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
    PUBLISH_HZ,
    STICK_DEADZONE,
    STOP_BURST_S,
    stop_command,
)
from .joy_input import button_pressed, joy_ready
from .ps4_layout_io import (
    default_layout,
    HOST_JETSON,
    HOST_PC,
    layout_filename_for_host,
    load_layout,
)
from .ps4_mapping import map_ps4_drive, ps4_boost
from .teleop_session import TeleopSession


def _positive(node: Node, name: str, default: float) -> float:
    value = float(node.declare_parameter(name, default).value)
    if value <= 0.0:
        raise ValueError(f'{name} must be positive')
    return value


def resolve_layout_path(layout_file: str, host: str) -> Path | None:
    if layout_file:
        return Path(layout_file).expanduser()
    share = Path(get_package_share_directory('operator_control'))
    return share / 'config' / layout_filename_for_host(host)


class RoverPs4(Node):
    def __init__(self) -> None:
        super().__init__('rover_ps4')
        frame_id = str(self.declare_parameter('frame_id', FRAME_ID).value)
        cmd_topic = str(self.declare_parameter('cmd_vel_topic', CMD_VEL_TOPIC).value)
        mode_topic = str(self.declare_parameter('drive_mode_topic', DRIVE_MODE_TOPIC).value)
        joy_topic = str(self.declare_parameter('joy_topic', JOY_TOPIC).value)
        host = str(self.declare_parameter('host', HOST_PC).value)
        layout_file = str(self.declare_parameter('layout_file', '').value)
        publish_hz = _positive(self, 'publish_hz', PUBLISH_HZ)
        stop_burst_s = float(self.declare_parameter('stop_burst_s', STOP_BURST_S).value)
        joy_timeout_s = _positive(self, 'joy_timeout_s', JOY_TIMEOUT_S)
        boost_decay_s = _positive(self, 'boost_release_decay_s', BOOST_RELEASE_DECAY_S)
        self._boost_mild = _positive(self, 'boost_mild', BOOST_MILD)
        self._boost_high = _positive(self, 'boost_high', BOOST_HIGH)
        self._deadzone = float(self.declare_parameter('stick_deadzone', STICK_DEADZONE).value)
        self._linear_scale = _positive(self, 'linear_scale', 1.0)
        self._angular_scale = _positive(self, 'angular_scale', 1.0)
        if stop_burst_s < 0.0:
            raise ValueError('stop_burst_s must be non-negative')
        if self._deadzone < 0.0 or self._deadzone >= 1.0:
            raise ValueError('stick_deadzone must be in [0, 1)')
        if self._boost_high < self._boost_mild:
            raise ValueError('boost_high must be at least boost_mild')
        if host not in (HOST_PC, HOST_JETSON):
            raise ValueError("host must be 'pc' or 'jetson'")
        if not frame_id or not cmd_topic or not mode_topic or not joy_topic:
            raise ValueError('frame_id and topic names must be non-empty')

        layout_path = resolve_layout_path(layout_file, host)
        if layout_path is None:
            self._layout = default_layout()
        else:
            self._layout = load_layout(layout_path)
            self.get_logger().info('Loaded PS4 layout from %s' % layout_path)

        self._deadman_idx = self._layout.button_index('deadman')
        self._min_buttons = self._layout.min_buttons
        self._min_axes = self._layout.min_axes
        self._publisher = ChassisCommandPublisher(self, frame_id, cmd_topic, mode_topic)
        self._session = TeleopSession(stop_burst_s, joy_timeout_s, boost_decay_s, self._boost_high)
        self._joy_sub = self.create_subscription(Joy, joy_topic, self._on_joy, 10)
        self._timer = self.create_timer(1.0 / publish_hz, self._on_tick)
        self.get_logger().info(
            'rover_ps4 ready: hold %s (btn %s) to drive, R1/R2 boost, host=%s'
            % (self._layout.deadman, self._deadman_idx, host)
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_stop(self) -> None:
        self._publisher.publish(self._session.hold_stop())

    def _on_joy(self, msg: Joy) -> None:
        now_s = self._now_s()
        if not joy_ready(msg.buttons, msg.axes, self._min_buttons, self._min_axes):
            self.get_logger().warning(
                'Joy message unusable (buttons=%s, axes=%s); publishing stop.'
                % (len(msg.buttons), len(msg.axes)),
                throttle_duration_sec=2.0,
            )
            self._session.note_joy(now_s)
            self._publish_stop()
            return

        self._session.note_joy(now_s)
        deadman = button_pressed(msg.buttons, self._deadman_idx)
        if deadman:
            command = map_ps4_drive(
                msg.buttons,
                msg.axes,
                self._layout,
                self._deadzone,
                self._linear_scale,
                self._angular_scale,
            )
            if not command_is_finite(command):
                self.get_logger().warning('Non-finite PS4 command; publishing stop.')
                self._publish_stop()
                self._session.prev_deadman = True
                return
            boost = ps4_boost(msg.buttons, self._layout, self._boost_mild, self._boost_high)
            self._session.on_deadman_press(command, boost)
        elif self._session.prev_deadman:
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
        if not command_is_finite(command):
            command = stop_command()
        self._publisher.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RoverPs4()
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
