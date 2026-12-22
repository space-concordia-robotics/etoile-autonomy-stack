"""
PS4 layout data: defaults, YAML load/save, and host file selection.

PC and Jetson currently ship the same DualShock 4 table. Launch picks
ps4_layout_pc.yaml or ps4_layout_jetson.yaml so the maps can diverge later
without changing the drive node.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import yaml

from .ps4_layout import DEADMAN, MODE_TOGGLE, PS4AxesLayout, PS4ButtonLayout

BUTTON_NAMES: tuple[str, ...] = tuple(member.name for member in PS4ButtonLayout)
AXIS_NAMES: tuple[str, ...] = tuple(member.name for member in PS4AxesLayout)

HOST_PC = 'pc'
HOST_JETSON = 'jetson'
LAYOUT_FILE_PC = 'ps4_layout_pc.yaml'
LAYOUT_FILE_JETSON = 'ps4_layout_jetson.yaml'

BUTTON_CAL_ORDER: tuple[str, ...] = (
    'X', 'CIRCLE', 'TRIANGLE', 'SQUARE',
    'L1', 'R1', 'L2', 'R2',
    'SHARE', 'OPTIONS', 'PS',
    'L3', 'R3',
)

AXIS_CAL_STEPS: tuple[tuple[str, str], ...] = (
    ('LEFT_STICK_X', 'Move the LEFT stick fully LEFT, then fully RIGHT'),
    ('LEFT_STICK_Y', 'Move the LEFT stick fully FORWARD, then fully BACK'),
    ('L2_ANALOG', 'Fully squeeze and release L2 (left trigger)'),
    ('RIGHT_STICK_X', 'Move the RIGHT stick fully LEFT, then fully RIGHT'),
    ('RIGHT_STICK_Y', 'Move the RIGHT stick fully FORWARD, then fully BACK'),
    ('R2_ANALOG', 'Fully squeeze and release R2 (right trigger)'),
    ('DPAD_X', 'Press D-pad LEFT, then RIGHT'),
    ('DPAD_Y', 'Press D-pad UP, then DOWN'),
)

MAX_LAYOUT_INDEX = 63


def _as_index(value: Any, label: str) -> int:
    try:
        index = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{label} must be an integer index') from exc
    if index < 0 or index > MAX_LAYOUT_INDEX:
        raise ValueError(f'{label} index {index} is out of range')
    return index


@dataclass
class Ps4Layout:
    """Resolved button/axis indices for one machine."""

    buttons: dict[str, int] = field(default_factory=dict)
    axes: dict[str, int] = field(default_factory=dict)
    deadman: str = 'L1'
    mode_toggle: str = 'OPTIONS'
    force_stop: str = 'SHARE'
    resume: str = 'PS'
    boost_mild: str = 'R1'
    boost_high: str = 'R2'
    device_hint: str = 'Wireless Controller'
    notes: str = ''

    def button_index(self, name_or_role: str) -> int:
        """Resolve a button enum name or semantic role to an index."""
        role_map = {
            'deadman': self.deadman,
            'mode_toggle': self.mode_toggle,
            'force_stop': self.force_stop,
            'resume': self.resume,
            'boost_mild': self.boost_mild,
            'boost_high': self.boost_high,
        }
        key = role_map.get(name_or_role, name_or_role)
        if isinstance(key, int):
            return _as_index(key, name_or_role)
        if key not in self.buttons:
            raise KeyError(f"Unknown button '{key}' in layout")
        return _as_index(self.buttons[key], key)

    def axis_index(self, name: str) -> int:
        if name not in self.axes:
            raise KeyError(f"Unknown axis '{name}' in layout")
        return _as_index(self.axes[name], name)

    @property
    def min_buttons(self) -> int:
        if not self.buttons:
            return 0
        return max(self.buttons.values()) + 1

    @property
    def min_axes(self) -> int:
        if not self.axes:
            return 0
        return max(self.axes.values()) + 1

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def default_layout() -> Ps4Layout:
    """Builtin DualShock 4 map (common Linux joydev enumeration)."""
    return Ps4Layout(
        buttons={member.name: int(member.value) for member in PS4ButtonLayout},
        axes={member.name: int(member.value) for member in PS4AxesLayout},
        deadman=DEADMAN.name,
        mode_toggle=MODE_TOGGLE.name,
        force_stop='SHARE',
        resume='PS',
        boost_mild='R1',
        boost_high='R2',
        device_hint='Wireless Controller',
        notes='Builtin default (common Linux DualShock 4 enumeration).',
    )


def _overlay_indices(base: dict[str, int], raw: Any, kind: str) -> dict[str, int]:
    merged = dict(base)
    if raw is None:
        return merged
    if not isinstance(raw, dict):
        raise ValueError(f'{kind} must be a mapping of names to indices')
    for key, value in raw.items():
        merged[str(key)] = _as_index(value, f'{kind}.{key}')
    return merged


def load_layout(path: str | Path) -> Ps4Layout:
    layout_path = Path(path).expanduser()
    if not layout_path.is_file():
        raise FileNotFoundError(f'PS4 layout file not found: {layout_path}')
    with layout_path.open('r', encoding='utf-8') as handle:
        raw = yaml.safe_load(handle) or {}
    if not isinstance(raw, dict):
        raise ValueError(f'PS4 layout file is not a mapping: {layout_path}')

    base = default_layout()
    buttons = _overlay_indices(base.buttons, raw.get('buttons'), 'buttons')
    axes = _overlay_indices(base.axes, raw.get('axes'), 'axes')
    layout = Ps4Layout(
        buttons=buttons,
        axes=axes,
        deadman=str(raw.get('deadman', base.deadman)),
        mode_toggle=str(raw.get('mode_toggle', base.mode_toggle)),
        force_stop=str(raw.get('force_stop', base.force_stop)),
        resume=str(raw.get('resume', base.resume)),
        boost_mild=str(raw.get('boost_mild', base.boost_mild)),
        boost_high=str(raw.get('boost_high', base.boost_high)),
        device_hint=str(raw.get('device_hint', base.device_hint)),
        notes=str(raw.get('notes', '')),
    )
    # Resolve required roles now so a bad YAML fails at load, not mid-drive.
    layout.button_index('deadman')
    layout.button_index('boost_mild')
    layout.button_index('boost_high')
    layout.axis_index('LEFT_STICK_X')
    layout.axis_index('LEFT_STICK_Y')
    return layout


def save_layout(layout: Ps4Layout, path: str | Path) -> Path:
    layout_path = Path(path).expanduser()
    layout_path.parent.mkdir(parents=True, exist_ok=True)
    header = (
        '# PS4 layout generated for this machine.\n'
        '# Load with: rover_ps4 layout_file:=<this path>\n'
        '# Re-run: ros2 run operator_control ps4_calibrate\n'
    )
    with layout_path.open('w', encoding='utf-8') as handle:
        handle.write(header)
        yaml.safe_dump(layout.to_dict(), handle, default_flow_style=False, sort_keys=False)
    return layout_path


def default_output_path() -> Path:
    return Path.home() / '.config' / 'rover' / 'ps4_layout.yaml'


def layout_filename_for_host(host: str) -> str:
    if host == HOST_PC:
        return LAYOUT_FILE_PC
    if host == HOST_JETSON:
        return LAYOUT_FILE_JETSON
    raise ValueError(f"host must be '{HOST_PC}' or '{HOST_JETSON}', got '{host}'")
