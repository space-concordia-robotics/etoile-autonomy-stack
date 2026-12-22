"""
Print PS4 button rising edges using a layout file or the builtin map.

Usage:
    ros2 run joy joy_node --ros-args -p device_name:="Wireless Controller"
    ros2 run operator_control joy_button_probe_ps4
    ros2 run operator_control ps4_calibrate
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from .joy_input import MAX_JOY_BUTTONS
from .ps4_layout_io import default_layout, load_layout


class JoyButtonProbePs4(Node):
    def __init__(self) -> None:
        super().__init__('joy_button_probe_ps4')
        layout_file = str(self.declare_parameter('layout_file', '').value)
        if layout_file:
            layout = load_layout(layout_file)
            self.get_logger().info('Using layout from %s' % layout_file)
        else:
            layout = default_layout()

        self._names = {index: name for name, index in layout.buttons.items()}
        self._deadman = layout.button_index('deadman')
        self._prev = [0] * MAX_JOY_BUTTONS
        self._prev_count = 0
        self._sub = self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.get_logger().info(
            'joy_button_probe_ps4 ready: press a pad button to see its index'
        )

    def _on_joy(self, msg: Joy) -> None:
        count = len(msg.buttons)
        if count > MAX_JOY_BUTTONS:
            self.get_logger().warning(
                'Joy buttons longer than %s; ignoring extra entries' % MAX_JOY_BUTTONS,
                throttle_duration_sec=2.0,
            )
            count = MAX_JOY_BUTTONS
        if count != self._prev_count:
            for index in range(MAX_JOY_BUTTONS):
                self._prev[index] = 0
            self._prev_count = count
        for index in range(count):
            current = 1 if int(msg.buttons[index]) == 1 else 0
            if current == 1 and self._prev[index] == 0:
                name = self._names.get(index, 'UNKNOWN')
                extra = ' (DEADMAN)' if index == self._deadman else ''
                self.get_logger().info(
                    'buttons[%s] PRESSED -> %s%s' % (index, name, extra)
                )
            self._prev[index] = current


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JoyButtonProbePs4()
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
