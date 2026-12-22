"""PS4 rover mapping: deadzone, drive, and boost."""

from operator_control.drive_command import DRIVE_NORMAL
from operator_control.ps4_layout import PS4AxesLayout, PS4ButtonLayout
from operator_control.ps4_layout_io import default_layout
from operator_control.ps4_mapping import deadzone, map_ps4_drive, ps4_boost


def _sample():
    buttons = [0] * 13
    axes = [0.0] * 8
    return buttons, axes


def test_deadzone_zeros_small_stick():
    assert deadzone(0.05, 0.08) == 0.0
    assert deadzone(-0.2, 0.08) == -0.2


def test_left_stick_maps_to_drive():
    buttons, axes = _sample()
    axes[PS4AxesLayout.LEFT_STICK_Y] = 0.7
    axes[PS4AxesLayout.LEFT_STICK_X] = -0.4
    command = map_ps4_drive(buttons, axes, default_layout(), 0.08)
    assert command.linear_x == 0.7
    assert command.angular_z == -0.4
    assert command.drive_mode == DRIVE_NORMAL


def test_deadzone_holds_small_inputs_at_zero():
    buttons, axes = _sample()
    axes[PS4AxesLayout.LEFT_STICK_Y] = 0.03
    axes[PS4AxesLayout.LEFT_STICK_X] = -0.02
    command = map_ps4_drive(buttons, axes, default_layout(), 0.08)
    assert command.linear_x == 0.0
    assert command.angular_z == 0.0


def test_boost_prefers_r2():
    buttons, _axes = _sample()
    layout = default_layout()
    assert ps4_boost(buttons, layout) == 1.0
    buttons[PS4ButtonLayout.R1] = 1
    assert ps4_boost(buttons, layout) == 1.5
    buttons[PS4ButtonLayout.R2] = 1
    assert ps4_boost(buttons, layout) == 2.0
