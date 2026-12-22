"""PS4 layout defaults, host YAML files, overlay, and missing files."""

from pathlib import Path

from operator_control.ps4_layout_io import (
    default_layout,
    layout_filename_for_host,
    load_layout,
)
import pytest


CONFIG = Path(__file__).resolve().parents[1] / 'config'


def test_default_layout_matches_dualshock_table():
    layout = default_layout()
    assert layout.button_index('deadman') == 4
    assert layout.button_index('L1') == 4
    assert layout.axis_index('LEFT_STICK_Y') == 1
    assert layout.min_buttons == 13
    assert layout.min_axes == 8


def test_pc_and_jetson_yaml_load():
    pc = load_layout(CONFIG / 'ps4_layout_pc.yaml')
    jetson = load_layout(CONFIG / 'ps4_layout_jetson.yaml')
    assert pc.button_index('deadman') == jetson.button_index('deadman')
    assert pc.axis_index('LEFT_STICK_X') == 0
    assert layout_filename_for_host('pc') == 'ps4_layout_pc.yaml'
    assert layout_filename_for_host('jetson') == 'ps4_layout_jetson.yaml'


def test_yaml_overlay_replaces_one_button(tmp_path):
    path = tmp_path / 'overlay.yaml'
    path.write_text('buttons:\n  L1: 9\ndeadman: L1\n', encoding='utf-8')
    layout = load_layout(path)
    assert layout.button_index('deadman') == 9
    assert layout.button_index('R1') == 5


def test_missing_layout_file_raises(tmp_path):
    missing = tmp_path / 'nope.yaml'
    with pytest.raises(FileNotFoundError):
        load_layout(missing)


def test_unknown_host_raises():
    with pytest.raises(ValueError):
        layout_filename_for_host('laptop')
