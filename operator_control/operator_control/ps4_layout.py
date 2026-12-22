from enum import IntEnum


class PS4ButtonLayout(IntEnum):
    """
    Button index mapping for a DualShock 4 (PS4) pad as reported by joy_node.

    Values are zero-based indices into sensor_msgs/Joy.buttons[]. This matches
    the common Linux joy/joydev DualShock 4 enumeration. Bluetooth pads can
    enumerate differently between kernels and drivers, so confirm the indices
    with joy_button_probe_ps4 before trusting deadman or boost mappings.
    """

    X = 0
    CIRCLE = 1
    TRIANGLE = 2
    SQUARE = 3
    L1 = 4
    R1 = 5
    L2 = 6
    R2 = 7
    SHARE = 8
    OPTIONS = 9
    PS = 10
    L3 = 11
    R3 = 12


class PS4AxesLayout(IntEnum):
    """Axis index mapping for a DualShock 4 (PS4) pad as reported by joy_node."""

    LEFT_STICK_X = 0
    LEFT_STICK_Y = 1
    L2_ANALOG = 2
    RIGHT_STICK_X = 3
    RIGHT_STICK_Y = 4
    R2_ANALOG = 5
    DPAD_X = 6
    DPAD_Y = 7


DEADMAN = PS4ButtonLayout.L1
MODE_TOGGLE = PS4ButtonLayout.OPTIONS

JOY_MIN_BUTTONS = int(PS4ButtonLayout.R3) + 1
JOY_MIN_AXES = int(PS4AxesLayout.DPAD_Y) + 1
