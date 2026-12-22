"""VKB rover mapping: drive, tank, pivot, boost, and stop cases."""

from operator_control.drive_command import (
    DRIVE_NORMAL,
    DRIVE_PIVOT_LEFT,
    DRIVE_PIVOT_RIGHT,
)
from operator_control.vkb_layout import VKBAxesLayout, VKBButtonLayout
from operator_control.vkb_mapping import map_vkb_drive, vkb_boost, VkbDriveState


def _sample():
    buttons = [0] * 29
    axes = [0.0] * 10
    return buttons, axes


def test_stick_maps_to_linear_and_yaw():
    buttons, axes = _sample()
    axes[VKBAxesLayout.STICK_Y] = 0.6
    axes[VKBAxesLayout.STICK_Z] = -0.3
    command = map_vkb_drive(buttons, axes, VkbDriveState(), 1.0)
    assert command.linear_x == 0.6
    assert command.angular_z == -0.3
    assert command.drive_mode == DRIVE_NORMAL


def test_tank_spin_overrides_sticks():
    buttons, axes = _sample()
    axes[VKBAxesLayout.STICK_Y] = 1.0
    buttons[VKBButtonLayout.A4_LEFT] = 1
    command = map_vkb_drive(buttons, axes, VkbDriveState(), 1.0)
    assert command.linear_x == 0.0
    assert command.angular_z == 1.0
    assert command.drive_mode == DRIVE_NORMAL


def test_pivot_latches_and_clears_on_second_press():
    buttons, axes = _sample()
    state = VkbDriveState()
    buttons[VKBButtonLayout.A3_LEFT] = 1
    command = map_vkb_drive(buttons, axes, state, 1.0)
    assert command.drive_mode == DRIVE_PIVOT_LEFT
    buttons[VKBButtonLayout.A3_LEFT] = 0
    map_vkb_drive(buttons, axes, state, 1.1)
    buttons[VKBButtonLayout.A3_LEFT] = 1
    command = map_vkb_drive(buttons, axes, state, 1.5)
    assert command.drive_mode == DRIVE_NORMAL


def test_right_pivot_uses_stick_z():
    buttons, axes = _sample()
    axes[VKBAxesLayout.STICK_Z] = 0.4
    buttons[VKBButtonLayout.A3_RIGHT] = 1
    command = map_vkb_drive(buttons, axes, VkbDriveState(), 1.0)
    assert command.linear_x == 0.0
    assert command.angular_z == 0.4
    assert command.drive_mode == DRIVE_PIVOT_RIGHT


def test_boost_prefers_high_trigger():
    buttons, _axes = _sample()
    assert vkb_boost(buttons) == 1.0
    buttons[VKBButtonLayout.TRIGGER_UP] = 1
    assert vkb_boost(buttons) == 1.5
    buttons[VKBButtonLayout.TRIGGER_DOWN] = 1
    assert vkb_boost(buttons) == 2.0
