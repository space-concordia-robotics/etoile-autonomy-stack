"""Deadman, stop burst, idle silence, and joy watchdog."""

from operator_control.drive_command import DriveCommand
from operator_control.teleop_session import TeleopSession


def _session():
    return TeleopSession(0.5, 0.4, 0.4, 2.0)


def test_idle_tick_publishes_nothing_before_first_drive():
    session = _session()
    session.note_joy(1.0)
    assert session.tick(1.0) is None


def test_deadman_publishes_boosted_command():
    session = _session()
    session.note_joy(1.0)
    session.on_deadman_press(DriveCommand(0.5, 0.0, 0), 2.0)
    command = session.tick(1.0)
    assert command is not None
    assert command.linear_x == 1.0


def test_release_bursts_stop_then_goes_silent():
    session = _session()
    session.note_joy(1.0)
    session.on_deadman_press(DriveCommand(0.5, 0.0, 0), 1.0)
    session.tick(1.0)
    stop = session.on_deadman_release(1.1)
    assert stop.linear_x == 0.0
    session.note_joy(1.2)
    burst = session.tick(1.2)
    assert burst is not None
    assert burst.linear_x == 0.0
    session.note_joy(1.7)
    assert session.tick(1.7) is None


def test_stale_joy_holds_stop():
    session = _session()
    session.note_joy(1.0)
    session.on_deadman_press(DriveCommand(0.5, 0.0, 0), 1.0)
    command = session.tick(1.5)
    assert command is not None
    assert command.linear_x == 0.0
    assert session.joy_stale
