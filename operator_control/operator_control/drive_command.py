"""Shared rover drive command values for chassis_drive."""

from __future__ import annotations

from dataclasses import dataclass
import math

DRIVE_NORMAL = 0
DRIVE_PIVOT_LEFT = 1
DRIVE_PIVOT_RIGHT = 2

CMD_VEL_TOPIC = '/chassis_drive/cmd_vel'
DRIVE_MODE_TOPIC = '/chassis_drive/drive_mode'
JOY_TOPIC = '/joy'
FRAME_ID = 'rover_origin'

STOP_BURST_S = 0.5
JOY_TIMEOUT_S = 0.4
PUBLISH_HZ = 20.0
BOOST_NONE = 1.0
BOOST_MILD = 1.5
BOOST_HIGH = 2.0
BOOST_RELEASE_DECAY_S = 0.4
PIVOT_COOLDOWN_S = 0.35
STICK_DEADZONE = 0.08


@dataclass(frozen=True)
class DriveCommand:
    """Normalized body twist plus chassis drive mode."""

    linear_x: float
    angular_z: float
    drive_mode: int


def stop_command() -> DriveCommand:
    return DriveCommand(0.0, 0.0, DRIVE_NORMAL)


def command_is_finite(command: DriveCommand) -> bool:
    return math.isfinite(command.linear_x) and math.isfinite(command.angular_z)


def apply_boost(command: DriveCommand, boost: float) -> DriveCommand:
    if not math.isfinite(boost) or boost <= 0.0:
        return stop_command()
    boosted = DriveCommand(
        command.linear_x * boost,
        command.angular_z * boost,
        command.drive_mode,
    )
    if not command_is_finite(boosted):
        return stop_command()
    return boosted


def update_effective_boost(
    effective: float,
    target: float,
    dt: float,
    decay_s: float,
    high_boost: float,
) -> float:
    """Snap boost up on press; decay toward 1.0 after release."""
    if not math.isfinite(effective) or not math.isfinite(target):
        return BOOST_NONE
    if target >= effective:
        return target
    span = max(high_boost - BOOST_NONE, 1e-6)
    rate = span / max(decay_s, 1e-3)
    step = max(dt, 0.0) * rate
    return max(target, effective - step)
