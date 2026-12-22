"""
Map a VKB Joy sample onto a chassis drive command.

Rover mapping matches the working VKB mux: D1 is unused here (the node owns
the deadman), STICK_Y/STICK_Z drive, A4 tank-spins, A3 latches pivot, and the
trigger buttons request boost.
"""

from __future__ import annotations

from .drive_command import (
    BOOST_HIGH,
    BOOST_MILD,
    BOOST_NONE,
    DRIVE_NORMAL,
    DRIVE_PIVOT_LEFT,
    DRIVE_PIVOT_RIGHT,
    DriveCommand,
    PIVOT_COOLDOWN_S,
)
from .joy_input import axis_value, button_pressed
from .vkb_layout import VKBAxesLayout, VKBButtonLayout

VKB_MIN_BUTTONS = int(VKBButtonLayout.TRIGGER_DOWN) + 1
VKB_MIN_AXES = int(VKBAxesLayout.STICK_Z) + 1
DEADMAN_BUTTON = VKBButtonLayout.D1


class VkbDriveState:
    """Pivot latch and A3 edge memory for one VKB teleop session."""

    def __init__(self) -> None:
        self.latched_pivot = DRIVE_NORMAL
        self.prev_a3_left = 0
        self.prev_a3_right = 0
        self.last_pivot_toggle_s = -1.0e9

    def clear_pivot(self) -> None:
        self.latched_pivot = DRIVE_NORMAL


def vkb_boost(buttons, mild: float = BOOST_MILD, high: float = BOOST_HIGH) -> float:
    if button_pressed(buttons, VKBButtonLayout.TRIGGER_DOWN):
        return high
    if button_pressed(buttons, VKBButtonLayout.TRIGGER_UP):
        return mild
    return BOOST_NONE


def _update_pivot(state: VkbDriveState, buttons, now_s: float, cooldown_s: float) -> None:
    a3_left = 1 if button_pressed(buttons, VKBButtonLayout.A3_LEFT) else 0
    a3_right = 1 if button_pressed(buttons, VKBButtonLayout.A3_RIGHT) else 0
    cooldown_ok = (now_s - state.last_pivot_toggle_s) >= cooldown_s
    if a3_left == 1 and state.prev_a3_left == 0 and cooldown_ok:
        if state.latched_pivot == DRIVE_PIVOT_LEFT:
            state.latched_pivot = DRIVE_NORMAL
        else:
            state.latched_pivot = DRIVE_PIVOT_LEFT
        state.last_pivot_toggle_s = now_s
    elif a3_right == 1 and state.prev_a3_right == 0 and cooldown_ok:
        if state.latched_pivot == DRIVE_PIVOT_RIGHT:
            state.latched_pivot = DRIVE_NORMAL
        else:
            state.latched_pivot = DRIVE_PIVOT_RIGHT
        state.last_pivot_toggle_s = now_s
    state.prev_a3_left = a3_left
    state.prev_a3_right = a3_right


def map_vkb_drive(
    buttons,
    axes,
    state: VkbDriveState,
    now_s: float,
    cooldown_s: float = PIVOT_COOLDOWN_S,
) -> DriveCommand:
    """Build an unboosted drive command. Tank spin wins over a latched pivot."""
    _update_pivot(state, buttons, now_s, cooldown_s)
    tank_turn = (
        (1 if button_pressed(buttons, VKBButtonLayout.A4_LEFT) else 0)
        - (1 if button_pressed(buttons, VKBButtonLayout.A4_RIGHT) else 0)
    )
    stick_y = axis_value(axes, VKBAxesLayout.STICK_Y)
    stick_z = axis_value(axes, VKBAxesLayout.STICK_Z)
    if tank_turn != 0:
        return DriveCommand(0.0, float(tank_turn), DRIVE_NORMAL)
    if state.latched_pivot != DRIVE_NORMAL:
        return DriveCommand(0.0, stick_z, state.latched_pivot)
    return DriveCommand(stick_y, stick_z, DRIVE_NORMAL)
