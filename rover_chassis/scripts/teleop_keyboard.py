#!/usr/bin/env python3
"""Keyboard teleop that streams TwistStamped commands for chassis_drive.

Drive keys command motion only while they are held. Releasing the key
publishes a stop, matching the hardware deadman: no input means no drive
command. j/l spin in place: linear.x is zero, so differential drive runs
one side forward and the other side reverse at the same wheel speed.
"""

import select
import sys
import termios
import time
import tty

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8

HELP = """
Keyboard teleop for /chassis_drive/cmd_vel
-----------------------------------------
   u    i    o
   j    k    l
   m    ,    .

Hold a drive key to move. Release it to stop.
i / , : forward / reverse
j / l : tank spin in place (left and right wheels opposite)
u / o : forward arc left / right
m / . : reverse arc
a / d : latch pivot left / pivot right (same key again returns to normal)
k     : stop and clear pivot
q/z   : increase/decrease speed and spin by 10%
CTRL-C to quit
"""

DRIVE_NORMAL = 0
DRIVE_PIVOT_LEFT = 1
DRIVE_PIVOT_RIGHT = 2

# linear sign, yaw sign, yaw mode: 0 none, 1 arc, 2 in-place spin.
MOVE = {
    'i': (1.0, 0.0, 0),
    ',': (-1.0, 0.0, 0),
    'j': (0.0, 1.0, 2),
    'l': (0.0, -1.0, 2),
    'u': (1.0, 1.0, 1),
    'o': (1.0, -1.0, 1),
    'm': (-1.0, 1.0, 1),
    '.': (-1.0, -1.0, 1),
}

SPEED_STEP = {
    'q': 1.1,
    'z': 0.9,
}

PUBLISH_PERIOD_S = 0.05
# Cover the OS delay before key repeat starts, then a short gap after repeats.
HOLD_REPEAT_DELAY_S = 0.70
HOLD_REPEAT_GAP_S = 0.25
STOP_BURST_S = 0.50
MAX_SPEED = 2.0
MAX_SPIN = 2.0
YAW_NONE = 0
YAW_ARC = 1
YAW_SPIN = 2


def read_key(settings, timeout_s):
    tty.setraw(sys.stdin.fileno())
    ready, _, _ = select.select([sys.stdin], [], [], timeout_s)
    key = ''
    if ready:
        key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def clamp(value, limit):
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


class KeyHold:
    """Track a held drive key from press and OS key-repeat characters."""

    def __init__(self):
        self.held_key = ''
        self.last_s = 0.0
        self.saw_repeat = False
        self.stop_until_s = 0.0

    def timeout_s(self):
        if self.saw_repeat:
            return HOLD_REPEAT_GAP_S
        return HOLD_REPEAT_DELAY_S

    def note_drive_key(self, key, now_s):
        if not key or now_s < 0.0:
            return False
        if key == self.held_key:
            self.saw_repeat = True
        else:
            self.saw_repeat = False
        self.held_key = key
        self.last_s = now_s
        self.stop_until_s = 0.0
        return True

    def still_held(self, now_s):
        if not self.held_key:
            return False
        return (now_s - self.last_s) <= self.timeout_s()

    def release(self, now_s):
        self.held_key = ''
        self.saw_repeat = False
        self.stop_until_s = now_s + STOP_BURST_S

    def in_stop_burst(self, now_s):
        return now_s < self.stop_until_s


class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.declare_parameter('frame_id', 'rover_origin')
        self.declare_parameter('cmd_vel_topic', '/chassis_drive/cmd_vel')
        self.declare_parameter('speed', 0.4)
        self.declare_parameter('spin', 0.6)
        self.declare_parameter('arc', 0.25)
        self.frame_id = self.get_parameter('frame_id').value
        topic = self.get_parameter('cmd_vel_topic').value
        self.speed = float(self.get_parameter('speed').value)
        self.spin = float(self.get_parameter('spin').value)
        self.arc = float(self.get_parameter('arc').value)
        if not self.frame_id or not topic:
            raise ValueError('frame_id and cmd_vel_topic must be non-empty')
        if self.speed <= 0.0 or self.spin <= 0.0 or self.arc <= 0.0:
            raise ValueError('speed, spin, and arc must be positive')
        self._pub = self.create_publisher(TwistStamped, topic, 10)
        self._mode_pub = self.create_publisher(UInt8, '/chassis_drive/drive_mode', 10)
        self._msg = TwistStamped()
        self._msg.header.frame_id = self.frame_id
        self._mode_msg = UInt8()
        self._linear = 0.0
        self._angular = 0.0
        self._drive_mode = DRIVE_NORMAL
        self._hold = KeyHold()

    def yaw_rate(self, mode):
        if mode == YAW_SPIN:
            return self.spin
        if mode == YAW_ARC:
            return self.arc
        if mode == YAW_NONE:
            return 0.0
        return None

    def set_drive_from_key(self, key):
        if key not in MOVE:
            return False
        linear_sign, yaw_sign, yaw_mode = MOVE[key]
        rate = self.yaw_rate(yaw_mode)
        if rate is None:
            return False
        if self._drive_mode != DRIVE_NORMAL:
            self._linear = 0.0
            self._angular = yaw_sign * self.spin
            return True
        self._linear = linear_sign * self.speed
        self._angular = yaw_sign * rate
        return True

    def clear_motion(self):
        self._linear = 0.0
        self._angular = 0.0

    def stop_motion(self, now_s, clear_pivot):
        self.clear_motion()
        if clear_pivot:
            self._drive_mode = DRIVE_NORMAL
        self._hold.release(now_s)

    def apply_key(self, key, now_s):
        if key == '\x03':
            return False
        if key in SPEED_STEP:
            self.speed = clamp(self.speed * SPEED_STEP[key], MAX_SPEED)
            self.spin = clamp(self.spin * SPEED_STEP[key], MAX_SPIN)
            self.arc = clamp(self.arc * SPEED_STEP[key], MAX_SPIN)
            print('speed %.2f m/s  spin %.2f rad/s  arc %.2f rad/s' %
                  (self.speed, self.spin, self.arc))
            if self._hold.held_key:
                self.set_drive_from_key(self._hold.held_key)
            return True
        if key == 'a':
            self._drive_mode = (
                DRIVE_NORMAL if self._drive_mode == DRIVE_PIVOT_LEFT else DRIVE_PIVOT_LEFT
            )
            self.clear_motion()
            return True
        if key == 'd':
            self._drive_mode = (
                DRIVE_NORMAL if self._drive_mode == DRIVE_PIVOT_RIGHT else DRIVE_PIVOT_RIGHT
            )
            self.clear_motion()
            return True
        if key == 'k':
            self.stop_motion(now_s, True)
            return True
        if key in MOVE:
            if not self.set_drive_from_key(key):
                return True
            self._hold.note_drive_key(key, now_s)
            return True
        if key:
            self.stop_motion(now_s, True)
        return True

    def tick(self, key, now_s):
        running = self.apply_key(key, now_s)
        if not running:
            return False
        if self._hold.held_key and not self._hold.still_held(now_s):
            self.stop_motion(now_s, True)
        if self._hold.still_held(now_s) or self._hold.in_stop_burst(now_s):
            self.publish_command()
        return True

    def publish_command(self):
        self._msg.header.stamp = self.get_clock().now().to_msg()
        self._msg.twist.linear.x = self._linear
        self._msg.twist.linear.y = 0.0
        self._msg.twist.linear.z = 0.0
        self._msg.twist.angular.x = 0.0
        self._msg.twist.angular.y = 0.0
        self._msg.twist.angular.z = self._angular
        self._mode_msg.data = self._drive_mode
        self._pub.publish(self._msg)
        self._mode_pub.publish(self._mode_msg)

    def stop(self):
        self.clear_motion()
        self._drive_mode = DRIVE_NORMAL
        self.publish_command()


def run(node, settings):
    print(HELP)
    print('speed %.2f m/s  spin %.2f rad/s  arc %.2f rad/s' %
          (node.speed, node.spin, node.arc))
    running = True
    # Operator loop: stays up until Ctrl-C or ROS shutdown.
    while running and rclpy.ok():
        now_s = time.monotonic()
        key = read_key(settings, PUBLISH_PERIOD_S)
        running = node.tick(key, now_s)
        rclpy.spin_once(node, timeout_sec=0.0)


def main():
    if not sys.stdin.isatty():
        print('teleop_keyboard needs a terminal', file=sys.stderr)
        return 1
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = None
    try:
        node = TeleopKeyboard()
        run(node, settings)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return 0


if __name__ == '__main__':
    sys.exit(main())
