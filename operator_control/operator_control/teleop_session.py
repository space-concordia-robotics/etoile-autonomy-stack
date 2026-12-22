"""
Deadman, stop-burst, and /joy watchdog state for rover teleop.

Hold the deadman to drive. Release publishes a stop burst, then idle teleop
sends no command. A stale /joy stream holds a stop so a dropped pad cannot
leave the last twist latched.
"""

from __future__ import annotations

from .drive_command import (
    apply_boost,
    BOOST_NONE,
    DriveCommand,
    stop_command,
    update_effective_boost,
)


class TeleopSession:
    def __init__(
        self,
        stop_burst_s: float,
        joy_timeout_s: float,
        boost_decay_s: float,
        high_boost: float,
    ) -> None:
        if stop_burst_s < 0.0 or joy_timeout_s <= 0.0 or boost_decay_s <= 0.0:
            raise ValueError('stop burst, joy timeout, and boost decay must be valid')
        self.stop_burst_s = stop_burst_s
        self.joy_timeout_s = joy_timeout_s
        self.boost_decay_s = boost_decay_s
        self.high_boost = high_boost
        self.deadman_held = False
        self.prev_deadman = False
        self.stop_burst_until_s = 0.0
        self.last_joy_s = 0.0
        self.have_joy = False
        self.joy_stale = False
        self.target_boost = BOOST_NONE
        self.effective_boost = BOOST_NONE
        self.cached: DriveCommand | None = None
        self.last_tick_s = 0.0

    def note_joy(self, now_s: float) -> None:
        self.last_joy_s = now_s
        self.have_joy = True
        self.joy_stale = False

    def hold_stop(self) -> DriveCommand:
        self.deadman_held = False
        self.prev_deadman = False
        self.cached = None
        self.target_boost = BOOST_NONE
        self.effective_boost = BOOST_NONE
        return stop_command()

    def on_deadman_press(self, command: DriveCommand, boost: float) -> None:
        self.deadman_held = True
        self.cached = command
        self.target_boost = boost

    def on_deadman_release(self, now_s: float) -> DriveCommand:
        self.deadman_held = False
        self.cached = None
        self.target_boost = BOOST_NONE
        self.effective_boost = BOOST_NONE
        self.stop_burst_until_s = now_s + self.stop_burst_s
        return stop_command()

    def tick(self, now_s: float) -> DriveCommand | None:
        """Return a command to publish, or None when idle teleop should stay silent."""
        dt = 0.0
        if self.last_tick_s > 0.0:
            dt = max(0.0, now_s - self.last_tick_s)
        self.last_tick_s = now_s
        self.effective_boost = update_effective_boost(
            self.effective_boost,
            self.target_boost,
            dt,
            self.boost_decay_s,
            self.high_boost,
        )

        if self.have_joy and (now_s - self.last_joy_s) > self.joy_timeout_s:
            self.joy_stale = True
            return self.hold_stop()
        if self.joy_stale:
            return stop_command()
        if not self.deadman_held:
            if now_s < self.stop_burst_until_s:
                return stop_command()
            return None
        if self.cached is None:
            return stop_command()
        return apply_boost(self.cached, self.effective_boost)
