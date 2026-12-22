"""Validate sensor_msgs/Joy samples at the teleop boundary."""

from __future__ import annotations

import math

MAX_JOY_BUTTONS = 64
MAX_JOY_AXES = 32


def joy_ready(buttons, axes, min_buttons: int, min_axes: int) -> bool:
    """Return True when the Joy arrays cover the required indices and axes are finite.

    Extra buttons and axes beyond the mapped controls are ignored. HID devices
    such as the VKB often report a long unused tail.
    """
    if buttons is None or axes is None:
        return False
    if min_buttons < 1 or min_axes < 1:
        return False
    if len(buttons) < min_buttons or len(axes) < min_axes:
        return False
    for index in range(min_axes):
        if not math.isfinite(float(axes[index])):
            return False
    return True


def button_pressed(buttons, index: int) -> bool:
    if index < 0 or index >= len(buttons):
        return False
    return int(buttons[index]) == 1


def axis_value(axes, index: int) -> float:
    if index < 0 or index >= len(axes):
        return 0.0
    value = float(axes[index])
    if not math.isfinite(value):
        return 0.0
    return value
