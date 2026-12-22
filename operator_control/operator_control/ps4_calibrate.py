r"""
Interactive PS4 button and axis calibration.

Walks each control, detects the index that moved, and writes a machine YAML
that rover_ps4 can load via layout_file.

Usage (joy_node must already be publishing /joy):

    ros2 run joy joy_node --ros-args -p device_name:="Wireless Controller"
    ros2 run operator_control ps4_calibrate

Then launch teleop with that file:

    ros2 launch operator_control operator_control.launch.py \\
        controller:=ps4 layout_file:=$HOME/.config/rover/ps4_layout.yaml
"""

from __future__ import annotations

from datetime import datetime, timezone
from pathlib import Path
import socket
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy

from .joy_input import MAX_JOY_AXES, MAX_JOY_BUTTONS
from .ps4_layout_io import (
    AXIS_CAL_STEPS,
    BUTTON_CAL_ORDER,
    default_layout,
    default_output_path,
    Ps4Layout,
    save_layout,
)

JOY_WAIT_S = 15.0
BUTTON_WAIT_S = 20.0
AXIS_WAIT_S = 25.0
POLL_S = 0.02
MAX_WAIT_POLLS = 2000


class JoySampler(Node):
    """Keep the latest /joy sample for the calibration prompts."""

    def __init__(self) -> None:
        super().__init__('ps4_calibrate')
        self._lock = threading.Lock()
        self._latest: Joy | None = None
        self._msg_count = 0
        self.create_subscription(Joy, '/joy', self._on_joy, 10)

    def _on_joy(self, msg: Joy) -> None:
        with self._lock:
            self._latest = msg
            self._msg_count += 1

    def latest(self) -> Joy | None:
        with self._lock:
            return self._latest

    def msg_count(self) -> int:
        with self._lock:
            return self._msg_count


def _prompt(text: str) -> None:
    print()
    print('=' * 60)
    print(text)
    print('=' * 60)
    input('Press ENTER when ready (then act within a few seconds)... ')


def _wait_for_joy(sampler: JoySampler, timeout_s: float = JOY_WAIT_S) -> Joy:
    deadline = time.time() + timeout_s
    polls = 0
    while time.time() < deadline and polls < MAX_WAIT_POLLS:
        polls += 1
        msg = sampler.latest()
        if msg is not None and (msg.buttons or msg.axes):
            return msg
        time.sleep(0.05)
    raise TimeoutError(
        'No /joy messages received. Start joy_node first:\n'
        '  ros2 run joy joy_node --ros-args -p device_name:="Wireless Controller"'
    )


def _bounded_count(length: int, cap: int) -> int:
    if length < 0:
        return 0
    if length > cap:
        return cap
    return length


def _capture_button(
    sampler: JoySampler,
    label: str,
    used: set[int],
    timeout_s: float = BUTTON_WAIT_S,
) -> int:
    _prompt('BUTTON: press and release  [%s]  once' % label)
    baseline = _wait_for_joy(sampler)
    prev = [0] * MAX_JOY_BUTTONS
    base_count = _bounded_count(len(baseline.buttons), MAX_JOY_BUTTONS)
    for index in range(base_count):
        prev[index] = 1 if int(baseline.buttons[index]) == 1 else 0
    deadline = time.time() + timeout_s
    polls = 0
    print('Waiting for [%s] (timeout %.0fs)...' % (label, timeout_s))

    while time.time() < deadline and polls < MAX_WAIT_POLLS:
        polls += 1
        msg = sampler.latest()
        if msg is None:
            time.sleep(POLL_S)
            continue
        count = _bounded_count(len(msg.buttons), MAX_JOY_BUTTONS)
        for index in range(count):
            current = 1 if int(msg.buttons[index]) == 1 else 0
            if current == 1 and prev[index] == 0:
                if index in used:
                    print('  (ignored buttons[%s] — already assigned)' % index)
                else:
                    print('  -> captured buttons[%s] for %s' % (index, label))
                    return index
            prev[index] = current
        time.sleep(POLL_S)

    raise TimeoutError('Timed out waiting for button [%s]' % label)


def _capture_axis(
    sampler: JoySampler,
    name: str,
    instruction: str,
    used: set[int],
    timeout_s: float = AXIS_WAIT_S,
    move_threshold: float = 0.45,
) -> int:
    _prompt('AXIS: %s\n  %s\n  (center sticks first, then move)' % (name, instruction))
    rest_msg = _wait_for_joy(sampler)
    rest = [0.0] * MAX_JOY_AXES
    rest_count = _bounded_count(len(rest_msg.axes), MAX_JOY_AXES)
    for index in range(rest_count):
        rest[index] = float(rest_msg.axes[index])
    print(
        'Rest snapshot (%s axes). Move now (need |delta| > %s)...'
        % (rest_count, move_threshold)
    )
    deadline = time.time() + timeout_s
    polls = 0
    best_idx = -1
    best_delta = 0.0

    while time.time() < deadline and polls < MAX_WAIT_POLLS:
        polls += 1
        msg = sampler.latest()
        if msg is None:
            time.sleep(POLL_S)
            continue
        count = min(rest_count, _bounded_count(len(msg.axes), MAX_JOY_AXES))
        for index in range(count):
            if index in used:
                continue
            delta = abs(float(msg.axes[index]) - rest[index])
            if delta > best_delta:
                best_delta = delta
                best_idx = index
        if best_delta >= move_threshold and best_idx >= 0:
            time.sleep(0.15)
            confirm_msg = sampler.latest()
            if confirm_msg is not None and best_idx < len(confirm_msg.axes):
                confirm = abs(float(confirm_msg.axes[best_idx]) - rest[best_idx])
                if confirm >= move_threshold * 0.7:
                    print(
                        '  -> captured axes[%s] for %s (delta=%.2f)'
                        % (best_idx, name, best_delta)
                    )
                    return best_idx
        time.sleep(POLL_S)

    raise TimeoutError(
        'Timed out waiting for axis [%s]. Largest delta seen was %.2f on index %s.'
        % (name, best_delta, best_idx)
    )


def _confirm_roles(layout: Ps4Layout) -> None:
    print()
    print('Semantic roles used by rover_ps4. Defaults are fine for most pads.')
    print('Press ENTER to keep the suggested value, or type a button NAME.')
    print('  Known buttons: %s' % ', '.join(sorted(layout.buttons.keys())))

    def ask(role: str, current: str) -> str:
        raw = input('  %s [%s]: ' % (role, current)).strip()
        if not raw:
            return current
        if raw not in layout.buttons:
            print("    '%s' not in captured buttons — keeping %s" % (raw, current))
            return current
        return raw

    layout.deadman = ask('deadman (hold to drive)', layout.deadman)
    layout.boost_mild = ask('boost_mild (R1)', layout.boost_mild)
    layout.boost_high = ask('boost_high (R2)', layout.boost_high)


def run_calibration(sampler: JoySampler, output_path: str) -> Path:
    print('PS4 layout calibrator')
    print('--------------------')
    print('Center sticks, release all buttons, then follow the prompts.')
    print('One control at a time. Already-captured indices are ignored.')

    _wait_for_joy(sampler)
    print('Receiving /joy (%s msgs so far).' % sampler.msg_count())

    layout = default_layout()
    hint = input('Device name hint [%s]: ' % layout.device_hint).strip()
    layout.device_hint = hint or layout.device_hint

    used_buttons: set[int] = set()
    buttons: dict[str, int] = {}
    for name in BUTTON_CAL_ORDER:
        index = _capture_button(sampler, name, used_buttons)
        buttons[name] = index
        used_buttons.add(index)
        print('  Release the button...')
        deadline = time.time() + 5.0
        polls = 0
        while time.time() < deadline and polls < MAX_WAIT_POLLS:
            polls += 1
            msg = sampler.latest()
            if msg is not None and index < len(msg.buttons) and msg.buttons[index] == 0:
                break
            time.sleep(0.05)
        time.sleep(0.2)

    used_axes: set[int] = set()
    axes: dict[str, int] = {}
    for name, instruction in AXIS_CAL_STEPS:
        index = _capture_axis(sampler, name, instruction, used_axes)
        axes[name] = index
        used_axes.add(index)
        print('  Return stick/trigger to rest...')
        time.sleep(0.6)

    layout.buttons = buttons
    layout.axes = axes
    layout.notes = (
        'Calibrated on host=%s at %s'
        % (socket.gethostname(), datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%MZ'))
    )

    _confirm_roles(layout)

    print()
    print('Captured layout:')
    print('  buttons:')
    for key, value in layout.buttons.items():
        print('    %s: %s' % (key, value))
    print('  axes:')
    for key, value in layout.axes.items():
        print('    %s: %s' % (key, value))
    print(
        '  roles: deadman=%s, boost=%s/%s'
        % (layout.deadman, layout.boost_mild, layout.boost_high)
    )

    confirm = input('\nWrite to %s? [Y/n] ' % output_path).strip().lower()
    if confirm in ('n', 'no'):
        print('Aborted — nothing written.')
        raise SystemExit(1)

    path = save_layout(layout, output_path)
    print('\nWrote %s' % path)
    print('Use it with:')
    print(
        '  ros2 launch operator_control operator_control.launch.py '
        'controller:=ps4 layout_file:=%s' % path
    )
    return path


def main(args=None) -> None:
    rclpy.init(args=args)
    sampler = JoySampler()
    output_path = str(
        sampler.declare_parameter('output_path', str(default_output_path())).value
    )

    spin_thread = threading.Thread(target=rclpy.spin, args=(sampler,), daemon=True)
    spin_thread.start()

    exit_code = 0
    try:
        time.sleep(0.5)
        run_calibration(sampler, output_path)
    except (TimeoutError, KeyboardInterrupt) as exc:
        print('\nCalibration stopped: %s' % exc, file=sys.stderr)
        exit_code = 1
    finally:
        sampler.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == '__main__':
    main()
