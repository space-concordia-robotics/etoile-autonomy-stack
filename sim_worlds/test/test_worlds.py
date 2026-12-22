"""Check that each sim world SDF and YAML record the same test geometry."""

from collections import deque
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORLDS_ROOT = PACKAGE_ROOT / 'worlds'
WORLD_NAMES = (
    'flat_pad',
    'terrain_chassis',
    'obstacle_field',
    'route_hill',
)
REQUIRED_PLUGINS = (
    'gz-sim-physics-system',
    'gz-sim-user-commands-system',
    'gz-sim-scene-broadcaster-system',
    'gz-sim-sensors-system',
)
SPAWN_KEYS = ('x', 'y', 'z', 'yaw')


def _load_world(name):
    world_dir = WORLDS_ROOT / name
    sdf_path = world_dir / f'{name}.sdf'
    yaml_path = world_dir / 'world.yaml'
    assert sdf_path.is_file(), sdf_path
    assert yaml_path.is_file(), yaml_path
    tree = ET.parse(sdf_path)
    with yaml_path.open('r', encoding='utf-8') as stream:
        metadata = yaml.safe_load(stream)
    return world_dir, tree, metadata


def _model_names(tree):
    world = tree.getroot().find('world')
    assert world is not None
    return [model.get('name') for model in world.findall('model')]


def test_every_world_has_sdf_yaml_and_harmonic_plugins():
    for name in WORLD_NAMES:
        _, tree, metadata = _load_world(name)
        world = tree.getroot().find('world')
        assert world is not None
        assert world.get('name') == name
        plugins = [plugin.get('filename') for plugin in world.findall('plugin')]
        for required in REQUIRED_PLUGINS:
            assert required in plugins
        assert metadata['world_file'] == f'{name}.sdf'
        spawn = metadata['spawn']
        for key in SPAWN_KEYS:
            assert key in spawn
            assert isinstance(float(spawn[key]), float)
        extent = metadata['extent_m']
        assert len(extent) == 2
        assert 0.0 <= float(spawn['x']) <= float(extent[0])
        assert 0.0 <= float(spawn['y']) <= float(extent[1])


def test_flat_pad_has_one_metre_grid():
    _, tree, metadata = _load_world('flat_pad')
    names = _model_names(tree)
    assert 'ground' in names
    assert 'grid_x_0' in names
    assert 'grid_x_20' in names
    assert 'grid_y_0' in names
    assert 'grid_y_20' in names
    assert metadata['extent_m'] == [20.0, 20.0]
    assert metadata['spawn']['x'] == 2.0
    assert metadata['spawn']['y'] == 10.0


def test_terrain_chassis_records_ramps_step_rock_and_washboard():
    _, tree, metadata = _load_world('terrain_chassis')
    names = _model_names(tree)
    slopes = [ramp['slope_deg'] for ramp in metadata['ramps']]
    assert slopes == [5.0, 10.0, 15.0, 20.0]
    colors = []
    for ramp in metadata['ramps']:
        assert ramp['name'] in names
        assert ramp['width_m'] == 4.0
        assert ramp['low_edge_z_m'] < 0.0
        colors.append(tuple(ramp['color']))
    assert len(set(colors)) == 4
    assert metadata['step']['height_m'] == 0.10
    assert metadata['step']['name'] in names
    assert metadata['rock']['height_m'] == 0.15
    assert metadata['rock']['name'] in names
    assert len(metadata['washboard']) == 8
    for index in range(8):
        assert f'washboard_{index}' in names


def _inflate_occupancy(metadata, inflate_m):
    """Mark a fixed grid where the rover body cannot stand."""
    extent = metadata['extent_m']
    res = 0.25
    nx = int(float(extent[0]) / res)
    ny = int(float(extent[1]) / res)
    occupied = [[False for _ in range(nx)] for _ in range(ny)]
    for obstacle in metadata['obstacles']:
        pose = obstacle['pose']
        if obstacle['type'] == 'box':
            half_x = 0.5 * float(obstacle['size_m'][0]) + inflate_m
            half_y = 0.5 * float(obstacle['size_m'][1]) + inflate_m
            _mark_box(occupied, res, pose['x'], pose['y'], half_x, half_y)
        else:
            _mark_circle(occupied, res, pose['x'], pose['y'], float(obstacle['radius_m']) + inflate_m)
    return occupied, res


def _mark_box(occupied, res, x, y, half_x, half_y):
    ny = len(occupied)
    nx = len(occupied[0])
    for iy in range(ny):
        cy = (iy + 0.5) * res
        if cy < y - half_y or cy > y + half_y:
            continue
        for ix in range(nx):
            cx = (ix + 0.5) * res
            if x - half_x <= cx <= x + half_x:
                occupied[iy][ix] = True


def _mark_circle(occupied, res, x, y, radius):
    ny = len(occupied)
    nx = len(occupied[0])
    radius_sq = radius * radius
    for iy in range(ny):
        cy = (iy + 0.5) * res
        for ix in range(nx):
            cx = (ix + 0.5) * res
            if (cx - x) * (cx - x) + (cy - y) * (cy - y) <= radius_sq:
                occupied[iy][ix] = True


def _reachable(occupied, res, origin):
    ny = len(occupied)
    nx = len(occupied[0])
    sx = int(origin[0] / res)
    sy = int(origin[1] / res)
    assert 0 <= sx < nx and 0 <= sy < ny
    assert not occupied[sy][sx]
    seen = {(sx, sy)}
    queue = deque([(sx, sy)])
    steps = 0
    limit = nx * ny
    while queue and steps < limit:
        steps += 1
        x, y = queue.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx_i = x + dx
            ny_i = y + dy
            if nx_i < 0 or ny_i < 0 or nx_i >= nx or ny_i >= ny:
                continue
            if (nx_i, ny_i) in seen or occupied[ny_i][nx_i]:
                continue
            seen.add((nx_i, ny_i))
            queue.append((nx_i, ny_i))
    return seen


def test_obstacle_field_yaml_matches_sdf_models():
    _, tree, metadata = _load_world('obstacle_field')
    names = set(_model_names(tree))
    course = metadata['lidar_course']
    assert course['requires_lidar'] is True
    assert course['direct_path_blocked'] is True
    assert course['wall_height_m'] >= 1.0
    assert 'barrier_start' in names
    assert 'barrier_mid' in names
    assert 'goal_post' in names
    assert 'dead_end_back' in names
    assert sum(1 for name in names if name.startswith('maze_')) >= 20
    assert len(metadata['obstacles']) >= 30
    for obstacle in metadata['obstacles']:
        assert obstacle['name'] in names
        assert obstacle['type'] in ('box', 'cylinder')


def test_obstacle_field_maze_keeps_a_wide_path():
    """A 0.70 m inflated body can reach the goal, and a straight drive cannot."""
    _, _, metadata = _load_world('obstacle_field')
    occupied, res = _inflate_occupancy(metadata, 0.70)
    spawn = metadata['spawn']
    seen = _reachable(occupied, res, (spawn['x'], spawn['y']))

    def reached(x, y):
        return (int(x / res), int(y / res)) in seen

    assert reached(28.0, 26.6)
    assert reached(24.2, 16.8)
    assert reached(24.2, 28.6)
    sy = int(spawn['y'] / res)
    sx = int(spawn['x'] / res)
    hit_x = None
    for ix in range(sx, len(occupied[0])):
        if occupied[sy][ix]:
            hit_x = (ix + 0.5) * res
            break
    assert hit_x is not None
    assert hit_x < 12.0


def test_route_hill_heightmap_posts_and_blocked_hidden_goal():
    world_dir, tree, metadata = _load_world('route_hill')
    names = _model_names(tree)
    assert 'terrain' in names
    assert 'hill_post' in names
    assert 'hidden_post' in names
    heightmap = world_dir / metadata['heightmap']['file']
    assert heightmap.is_file()
    assert (world_dir / 'sand_diffuse.png').is_file()
    assert (world_dir / 'flat_normal.png').is_file()
    assert metadata['heightmap']['size_px'] == 257
    assert metadata['source']['crop_sw_m'] == [1005, 243]
    assert metadata['source']['crop_size_m'] == 180
    assert metadata['spawn_terrain_z_m'] < 0.25 * metadata['heightmap']['relief_m']
    assert metadata['spawn']['z'] < metadata['goals']['hill_post']['z'] - 10.0
    assert metadata['line_of_sight']['spawn_to_hidden_post_blocked'] is True
    blocked = [item for item in metadata['approaches'] if item['blocked']]
    opened = [
        item for item in metadata['approaches']
        if (not item['blocked']) and item['max_slope_deg'] < 10.0
    ]
    assert len(blocked) >= 2
    assert len(opened) >= 2
    sdf = (world_dir / 'route_hill.sdf').read_text(encoding='utf-8')
    assert '<uri>heightmap.png</uri>' in sdf
    assert '<normal>flat_normal.png</normal>' in sdf
