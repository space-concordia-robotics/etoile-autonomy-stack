"""Joy boundary checks."""

from operator_control.joy_input import axis_value, button_pressed, joy_ready


def test_joy_ready_accepts_covering_finite_sample():
    buttons = [0] * 22
    axes = [0.0] * 6
    assert joy_ready(buttons, axes, 22, 6)


def test_joy_ready_accepts_long_hid_sample():
    buttons = [0] * 79
    axes = [0.0] * 103
    assert joy_ready(buttons, axes, 22, 6)


def test_joy_ready_rejects_short_sample():
    assert not joy_ready([0] * 4, [0.0] * 6, 22, 6)
    assert not joy_ready([0] * 22, [0.0] * 2, 22, 6)


def test_joy_ready_rejects_non_finite_axis():
    axes = [0.0] * 6
    axes[1] = float('nan')
    assert not joy_ready([0] * 22, axes, 22, 6)


def test_button_and_axis_out_of_range_are_safe():
    assert not button_pressed([1], 4)
    assert axis_value([0.5], 3) == 0.0
