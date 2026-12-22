"""Check the world launch file names and spawn loader."""

from pathlib import Path
import importlib.util


LAUNCH_PATH = Path(__file__).resolve().parents[1] / 'launch' / 'sim_world.launch.py'


def _load_launch_module():
    spec = importlib.util.spec_from_file_location('sim_world_launch', LAUNCH_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_launch_lists_the_four_worlds():
    module = _load_launch_module()
    assert module.WORLD_NAMES == (
        'flat_pad',
        'terrain_chassis',
        'obstacle_field',
        'route_hill',
    )
    source = LAUNCH_PATH.read_text(encoding='utf-8')
    assert 'def generate_launch_description()' in source
    assert "default_value='flat_pad'" in source


def test_unknown_world_is_rejected():
    module = _load_launch_module()
    try:
        module._load_world('empty')
    except RuntimeError as exc:
        assert 'Unknown world' in str(exc)
    else:
        raise AssertionError('unknown world should fail')
