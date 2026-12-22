"""
Map a PS4 Joy sample onto a chassis drive command.

Left stick drives and turns. R1/R2 request boost. Drive mode stays normal,
matching the current PS4 mux.
"""

from __future__ import annotations

from .drive_command import (
    BOOST_HIGH,
    BOOST_MILD,
    BOOST_NONE,
    DRIVE_NORMAL,
    DriveCommand,
    STICK_DEADZONE,
)
from .joy_input import axis_value, button_pressed
from .ps4_layout_io import Ps4Layout


def deadzone(value: float, threshold: float) -> float:
    if abs(value) < threshold:
        return 0.0
    return value


def ps4_boost(
    buttons,
    layout: Ps4Layout,
    mild: float = BOOST_MILD,
    high: float = BOOST_HIGH,
) -> float:
    if button_pressed(buttons, layout.button_index('boost_high')):
        return high
    if button_pressed(buttons, layout.button_index('boost_mild')):
        return mild
    return BOOST_NONE


def map_ps4_drive(
    buttons,
    axes,
    layout: Ps4Layout,
    deadzone_threshold: float = STICK_DEADZONE,
    linear_scale: float = 1.0,
    angular_scale: float = 1.0,
) -> DriveCommand:
    stick_fwd = deadzone(
        axis_value(axes, layout.axis_index('LEFT_STICK_Y')),
        deadzone_threshold,
    )
    stick_turn = deadzone(
        axis_value(axes, layout.axis_index('LEFT_STICK_X')),
        deadzone_threshold,
    )
    return DriveCommand(
        stick_fwd * linear_scale,
        stick_turn * angular_scale,
        DRIVE_NORMAL,
    )
