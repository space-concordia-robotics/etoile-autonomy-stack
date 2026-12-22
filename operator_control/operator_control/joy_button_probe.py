"""
Print VKB button rising edges against VKBButtonLayout.

Usage:
    ros2 run joy joy_node
    ros2 run operator_control joy_button_probe
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from .joy_input import MAX_JOY_BUTTONS
from .vkb_layout import VKBButtonLayout


def _reverse_map() -> dict[int, str]:
    return {member.value: member.name for member in VKBButtonLayout}


class JoyButtonProbe(Node):
    def __init__(self) -> None:
        super().__init__('joy_button_probe')
        self._names = _reverse_map()
        self._prev = [0] * MAX_JOY_BUTTONS
        self._prev_count = 0
        self._sub = self.create_subscription(Joy, '/joy', self._on_joy, 10)
        self.get_logger().info(
            'joy_button_probe ready: press a VKB button to see its index and name'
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
                self.get_logger().info(
                    'buttons[%s] PRESSED -> %s' % (index, name)
                )
            self._prev[index] = current


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JoyButtonProbe()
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
