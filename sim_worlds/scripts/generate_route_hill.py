#!/usr/bin/env python3
"""Crop the fused MDRS DEM into the route_hill Gazebo heightmap world.

The world frame matches the crop: south-west corner at the origin, x east,
y north, z relative to the lowest heightmap vertex.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml


WORLD_NAME = 'route_hill'
HEIGHTMAP_FILE = 'heightmap.png'
DIFFUSE_TEXTURE_FILE = 'sand_diffuse.png'
NORMAL_TEXTURE_FILE = 'flat_normal.png'
DEFAULT_ELEVATION = Path(
    '/home/mach/projects/autonomy-nav2/src/mdrs_terrain_maps/maps/'
    'mdrs_sqmi_fused/elevation.tif'
)
MAP_SIZE_M = 1700
CROP_SW_X_M = 1005
CROP_SW_Y_M = 243
CROP_SIZE_M = 180
HEIGHTMAP_SIZE_PX = 257
SPAWN_CLEARANCE_M = 1.2
SPAWN_HEIGHT_ABOVE_TERRAIN_M = 0.5
EASY_SLOPE_DEG = 8.0
BLOCKED_SLOPE_DEG = 15.0
POST_LENGTH_M = 1.2
POST_RADIUS_M = 0.08
CAMERA_HEIGHT_M = 1.2
TARGET_HEIGHT_M = 1.0
LOS_SAMPLES = 120
MAX_SEARCH_CELLS = 180 * 180
MAX_APPROACH_SAMPLES = 80


def _package_root() -> Path:
    here = Path(__file__).resolve()
    source = here.parents[1]
    if (source / 'package.xml').is_file() and (source / 'worlds').is_dir():
        return source
    cwd = Path.cwd()
    for parent in (cwd, *cwd.parents):
        candidate = parent / 'sim_worlds'
        if (candidate / 'package.xml').is_file() and (candidate / 'worlds').is_dir():
            return candidate
    raise FileNotFoundError(
        'Cannot find the sim_worlds source tree; pass --output-dir'
    )


def _is_heightmap_size(size_px: int) -> bool:
    n = size_px - 1
    return size_px >= 3 and (n & (n - 1)) == 0


def load_crop(elevation_path: Path) -> np.ndarray:
    import rasterio

    if not elevation_path.is_file():
        raise FileNotFoundError(f'Elevation raster does not exist: {elevation_path}')
    with rasterio.open(elevation_path) as dataset:
        elevation = dataset.read(1).astype(np.float64)
        nodata = dataset.nodata
        resolution = float(abs(dataset.transform.a))
    if elevation.shape != (MAP_SIZE_M, MAP_SIZE_M):
        raise ValueError(
            f'Expected a {MAP_SIZE_M} x {MAP_SIZE_M} raster, got {elevation.shape}'
        )
    if not math.isclose(resolution, 1.0):
        raise ValueError(f'Expected 1 m cells, got {resolution}')
    row0 = MAP_SIZE_M - (CROP_SW_Y_M + CROP_SIZE_M)
    crop = elevation[row0:row0 + CROP_SIZE_M, CROP_SW_X_M:CROP_SW_X_M + CROP_SIZE_M]
    valid = np.isfinite(crop)
    if nodata is not None:
        valid &= crop != nodata
    if not np.all(valid):
        raise ValueError('route_hill crop contains no-data cells')
    return crop


def resample_to_vertices(elevation_m: np.ndarray, size_px: int) -> np.ndarray:
    if not _is_heightmap_size(size_px):
        raise ValueError(f'Heightmap size must be 2^n + 1, got {size_px}')
    rows, cols = elevation_m.shape
    if rows != cols:
        raise ValueError(f'Crop must be square, got {cols} x {rows}')
    extent_m = float(rows)
    positions = np.arange(size_px) * (extent_m / (size_px - 1))
    fractional = positions / 1.0 - 0.5
    grid_rows, grid_cols = np.meshgrid(fractional, fractional, indexing='ij')
    r0 = np.clip(np.floor(grid_rows).astype(int), 0, rows - 2)
    c0 = np.clip(np.floor(grid_cols).astype(int), 0, cols - 2)
    fr = np.clip(grid_rows - r0, 0.0, 1.0)
    fc = np.clip(grid_cols - c0, 0.0, 1.0)
    top = elevation_m[r0, c0] * (1.0 - fc) + elevation_m[r0, c0 + 1] * fc
    bottom = elevation_m[r0 + 1, c0] * (1.0 - fc) + elevation_m[r0 + 1, c0 + 1] * fc
    return top * (1.0 - fr) + bottom * fr


class Heightmap:
    def __init__(self, heights_m: np.ndarray, extent_m: float):
        if heights_m.ndim != 2 or heights_m.shape[0] != heights_m.shape[1]:
            raise ValueError('Heightmap must be a square array')
        self.heights_m = heights_m
        self.extent_m = extent_m

    @property
    def size_px(self) -> int:
        return int(self.heights_m.shape[0])

    @property
    def spacing_m(self) -> float:
        return self.extent_m / (self.size_px - 1)

    @property
    def relief_m(self) -> float:
        return float(np.max(self.heights_m))

    def height(self, x: float, y: float) -> float:
        last = self.size_px - 1
        col = min(max(x / self.spacing_m, 0.0), last)
        row = min(max((self.extent_m - y) / self.spacing_m, 0.0), last)
        c0, r0 = min(int(col), last - 1), min(int(row), last - 1)
        fc, fr = col - c0, row - r0
        h = self.heights_m
        top = h[r0, c0] * (1.0 - fc) + h[r0, c0 + 1] * fc
        bottom = h[r0 + 1, c0] * (1.0 - fc) + h[r0 + 1, c0 + 1] * fc
        return float(top * (1.0 - fr) + bottom * fr)

    def max_height_in_disk(self, x: float, y: float, radius_m: float) -> float:
        step = min(self.spacing_m, 0.25)
        offsets = np.arange(-radius_m, radius_m + 1e-9, step)
        if offsets.size > 64:
            raise ValueError('Spawn clearance disk is too large')
        highest = self.height(x, y)
        for dy in offsets:
            for dx in offsets:
                if dx * dx + dy * dy <= radius_m * radius_m:
                    highest = max(highest, self.height(x + dx, y + dy))
        return highest


def slope_deg_map(heightmap: Heightmap) -> np.ndarray:
    gy, gx = np.gradient(heightmap.heights_m, heightmap.spacing_m, heightmap.spacing_m)
    # Row index increases south, so gy is d(height)/d(-north). Magnitude is enough.
    return np.degrees(np.arctan(np.hypot(gx, gy)))


def slope_at(heightmap: Heightmap, slope_deg: np.ndarray, x: float, y: float) -> float:
    last = heightmap.size_px - 1
    col = int(round(min(max(x / heightmap.spacing_m, 0.0), last)))
    row = int(round(min(max((heightmap.extent_m - y) / heightmap.spacing_m, 0.0), last)))
    return float(slope_deg[row, col])


def los_blocked(
    heightmap: Heightmap,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
) -> bool:
    x0, y0 = start_xy
    x1, y1 = goal_xy
    z0 = heightmap.height(x0, y0) + CAMERA_HEIGHT_M
    z1 = heightmap.height(x1, y1) + TARGET_HEIGHT_M
    for i in range(1, LOS_SAMPLES):
        t = i / LOS_SAMPLES
        x = x0 + t * (x1 - x0)
        y = y0 + t * (y1 - y0)
        ray_z = z0 + t * (z1 - z0)
        if heightmap.height(x, y) + 0.3 > ray_z:
            return True
    return False


def max_slope_along(
    heightmap: Heightmap,
    slope_deg: np.ndarray,
    start_xy: tuple[float, float],
    heading_rad: float,
    distance_m: float,
) -> float:
    peak = 0.0
    steps = min(MAX_APPROACH_SAMPLES, max(1, int(math.ceil(distance_m))))
    for i in range(steps + 1):
        dist = distance_m * i / steps
        x = start_xy[0] + dist * math.cos(heading_rad)
        y = start_xy[1] + dist * math.sin(heading_rad)
        if not (0.0 <= x <= heightmap.extent_m and 0.0 <= y <= heightmap.extent_m):
            break
        peak = max(peak, slope_at(heightmap, slope_deg, x, y))
    return peak


def choose_spawn(heightmap: Heightmap, slope_deg: np.ndarray, peak_xy: tuple[float, float]):
    # Start at the bottom of the hill: lowest easy cell, then closest to the peak.
    best = None
    best_key = None
    searched = 0
    for iy in range(CROP_SIZE_M):
        for ix in range(CROP_SIZE_M):
            searched += 1
            if searched > MAX_SEARCH_CELLS:
                raise RuntimeError('Spawn search exceeded the crop cell cap')
            x = ix + 0.5
            y = iy + 0.5
            if min(x, y, heightmap.extent_m - x, heightmap.extent_m - y) < 4.0:
                continue
            if slope_at(heightmap, slope_deg, x, y) > EASY_SLOPE_DEG:
                continue
            height_m = heightmap.height(x, y)
            dist_peak = (x - peak_xy[0]) ** 2 + (y - peak_xy[1]) ** 2
            key = (height_m, dist_peak)
            if best is None or key < best_key:
                best = (x, y)
                best_key = key
    if best is None:
        raise RuntimeError('No easy-slope spawn cell found on the route_hill crop')
    if heightmap.height(*best) > 0.25 * heightmap.relief_m:
        raise RuntimeError('Lowest easy spawn is still high on the hill')
    return best


def choose_hidden_post(
    heightmap: Heightmap,
    slope_deg: np.ndarray,
    spawn_xy: tuple[float, float],
    peak_xy: tuple[float, float],
):
    # Search the far side of the peak from the spawn, capped at the crop.
    searched = 0
    best = None
    best_score = None
    away_x = peak_xy[0] - spawn_xy[0]
    away_y = peak_xy[1] - spawn_xy[1]
    for iy in range(CROP_SIZE_M):
        for ix in range(CROP_SIZE_M):
            searched += 1
            if searched > MAX_SEARCH_CELLS:
                raise RuntimeError('Hidden-post search exceeded the crop cell cap')
            x = ix + 0.5
            y = iy + 0.5
            if min(x, y, heightmap.extent_m - x, heightmap.extent_m - y) < 3.0:
                continue
            rel_x = x - peak_xy[0]
            rel_y = y - peak_xy[1]
            if rel_x * away_x + rel_y * away_y <= 15.0:
                continue
            if not los_blocked(heightmap, spawn_xy, (x, y)):
                continue
            dist_peak = math.hypot(rel_x, rel_y)
            if dist_peak < 20.0 or dist_peak > 55.0:
                continue
            score = dist_peak + 0.1 * slope_at(heightmap, slope_deg, x, y)
            if best is None or score < best_score:
                best = (x, y)
                best_score = score
    if best is None:
        raise RuntimeError('No hidden post behind the ridge has blocked line of sight')
    return best


def approach_report(heightmap: Heightmap, slope_deg: np.ndarray, peak_xy: tuple[float, float]):
    approaches = []
    blocked = 0
    opened = 0
    for step in range(8):
        heading = step * math.pi / 4.0
        max_slope = max_slope_along(heightmap, slope_deg, peak_xy, heading + math.pi, 40.0)
        is_blocked = max_slope >= BLOCKED_SLOPE_DEG
        approaches.append({
            'heading_deg': round(math.degrees(heading), 1),
            'max_slope_deg': round(max_slope, 2),
            'blocked': is_blocked,
        })
        if is_blocked:
            blocked += 1
        elif max_slope < 10.0:
            opened += 1
    if blocked < 2 or opened < 2:
        raise RuntimeError(
            f'Crop approaches are not mixed: blocked={blocked}, open_under_10deg={opened}'
        )
    return approaches


def write_textures(output_dir: Path) -> None:
    rng = np.random.default_rng(7)
    sand = np.array([196, 150, 112], dtype=np.float64)
    noise = rng.normal(0.0, 9.0, size=(256, 256, 1))
    diffuse = np.clip(sand + noise, 0, 255).astype(np.uint8)
    Image.fromarray(diffuse, mode='RGB').save(output_dir / DIFFUSE_TEXTURE_FILE)
    normal = np.tile(np.array([128, 128, 255], dtype=np.uint8), (4, 4, 1))
    Image.fromarray(normal, mode='RGB').save(output_dir / NORMAL_TEXTURE_FILE)


def post_sdf(name: str, x: float, y: float, z: float, rgb: tuple[float, float, float]) -> str:
    r, g, b = rgb
    return f'''    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            <cylinder>
              <radius>{POST_RADIUS_M}</radius>
              <length>{POST_LENGTH_M}</length>
            </cylinder>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder>
              <radius>{POST_RADIUS_M}</radius>
              <length>{POST_LENGTH_M}</length>
            </cylinder>
          </geometry>
          <material>
            <ambient>{r} {g} {b} 1</ambient>
            <diffuse>{r} {g} {b} 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
'''


def world_sdf(extent_m: float, relief_m: float, posts_xml: str) -> str:
    half = 0.5 * extent_m
    heightmap_geometry = f'''<heightmap>
              <uri>{HEIGHTMAP_FILE}</uri>
              <size>{extent_m:g} {extent_m:g} {relief_m:.4f}</size>'''
    return f'''<?xml version="1.0"?>
<!-- Generated by sim_worlds generate_route_hill. Do not edit. -->
<sdf version="1.9">
  <world name="{WORLD_NAME}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <!-- Custom worlds must list the default systems; the ros_gz_sim spawner
         needs UserCommands. -->
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.62 0.52 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>{half:g} {half:g} 200 0 0 0</pose>
      <diffuse>0.9 0.85 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.85</direction>
    </light>

    <model name="terrain">
      <static>true</static>
      <pose>{half:g} {half:g} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry>
            {heightmap_geometry}
            </heightmap>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            {heightmap_geometry}
              <pos>{half:g} {half:g} 0</pos>
              <texture>
                <diffuse>{DIFFUSE_TEXTURE_FILE}</diffuse>
                <normal>{NORMAL_TEXTURE_FILE}</normal>
                <size>{extent_m:g}</size>
              </texture>
            </heightmap>
          </geometry>
        </visual>
      </link>
    </model>
{posts_xml}  </world>
</sdf>
'''


def generate(elevation_path: Path, output_dir: Path) -> None:
    crop = load_crop(elevation_path)
    vertices = resample_to_vertices(crop, HEIGHTMAP_SIZE_PX)
    vertex_minimum = float(np.min(vertices))
    heights = vertices - vertex_minimum
    relief = float(np.max(heights))
    if relief <= 0.0:
        raise RuntimeError('route_hill crop has no relief')
    levels = np.round(heights / relief * 65535.0).astype(np.uint16)
    heightmap = Heightmap(levels / 65535.0 * relief, float(CROP_SIZE_M))
    slope_deg = slope_deg_map(heightmap)

    peak_index = np.unravel_index(int(np.argmax(heightmap.heights_m)), heightmap.heights_m.shape)
    peak_row, peak_col = int(peak_index[0]), int(peak_index[1])
    peak_x = peak_col * heightmap.spacing_m
    peak_y = heightmap.extent_m - peak_row * heightmap.spacing_m
    peak_xy = (peak_x, peak_y)

    spawn_xy = choose_spawn(heightmap, slope_deg, peak_xy)
    hidden_xy = choose_hidden_post(heightmap, slope_deg, spawn_xy, peak_xy)
    approaches = approach_report(heightmap, slope_deg, peak_xy)
    hill_visible = not los_blocked(heightmap, spawn_xy, peak_xy)
    if not los_blocked(heightmap, spawn_xy, hidden_xy):
        raise RuntimeError('Hidden post is visible from the spawn')

    spawn_z = (
        heightmap.max_height_in_disk(spawn_xy[0], spawn_xy[1], SPAWN_CLEARANCE_M)
        + SPAWN_HEIGHT_ABOVE_TERRAIN_M
    )
    yaw = math.atan2(peak_xy[1] - spawn_xy[1], peak_xy[0] - spawn_xy[0])
    hill_z = heightmap.height(*peak_xy) + 0.5 * POST_LENGTH_M
    hidden_z = heightmap.height(*hidden_xy) + 0.5 * POST_LENGTH_M

    output_dir.mkdir(parents=True, exist_ok=True)
    Image.fromarray(levels, mode='I;16').save(output_dir / HEIGHTMAP_FILE)
    write_textures(output_dir)
    posts = (
        post_sdf('hill_post', peak_x, peak_y, hill_z, (0.85, 0.25, 0.15))
        + post_sdf('hidden_post', hidden_xy[0], hidden_xy[1], hidden_z, (0.20, 0.35, 0.80))
    )
    (output_dir / f'{WORLD_NAME}.sdf').write_text(
        world_sdf(float(CROP_SIZE_M), heightmap.relief_m, posts),
        encoding='utf-8',
    )
    metadata = {
        'name': WORLD_NAME,
        'world_file': f'{WORLD_NAME}.sdf',
        'frame': 'SW corner of the MDRS crop at origin, x east, y north, z up',
        'extent_m': [float(CROP_SIZE_M), float(CROP_SIZE_M)],
        'heightmap': {
            'file': HEIGHTMAP_FILE,
            'size_px': HEIGHTMAP_SIZE_PX,
            'extent_m': float(CROP_SIZE_M),
            'spacing_m': heightmap.spacing_m,
            'relief_m': heightmap.relief_m,
            'min_elevation_m': vertex_minimum,
            'max_elevation_m': vertex_minimum + heightmap.relief_m,
        },
        'source': {
            'elevation': str(elevation_path),
            'map_size_m': MAP_SIZE_M,
            'crop_sw_m': [CROP_SW_X_M, CROP_SW_Y_M],
            'crop_size_m': CROP_SIZE_M,
        },
        'spawn': {
            'x': spawn_xy[0],
            'y': spawn_xy[1],
            'z': spawn_z,
            'yaw': yaw,
            'clearance_radius_m': SPAWN_CLEARANCE_M,
        },
        'goals': {
            'hill_post': {
                'x': peak_x,
                'y': peak_y,
                'z': hill_z,
                'pass_distance_m': 1.0,
            },
            'hidden_post': {
                'x': hidden_xy[0],
                'y': hidden_xy[1],
                'z': hidden_z,
                'pass_distance_m': 1.0,
            },
        },
        'line_of_sight': {
            'spawn_to_hill_post_blocked': not hill_visible,
            'spawn_to_hidden_post_blocked': True,
        },
        'spawn_terrain_z_m': heightmap.height(*spawn_xy),
        'approaches': approaches,
    }
    with (output_dir / 'world.yaml').open('w', encoding='utf-8') as stream:
        yaml.safe_dump(metadata, stream, sort_keys=False)
    print(
        f'Wrote {output_dir / (WORLD_NAME + ".sdf")} '
        f'({CROP_SIZE_M} m, relief {heightmap.relief_m:.1f} m); '
        f'spawn ({spawn_xy[0]:.1f}, {spawn_xy[1]:.1f}, {spawn_z:.2f})'
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elevation', type=Path, default=DEFAULT_ELEVATION)
    parser.add_argument(
        '--output-dir',
        type=Path,
        default=_package_root() / 'worlds' / WORLD_NAME,
    )
    args = parser.parse_args()
    try:
        generate(args.elevation.expanduser().resolve(), args.output_dir.expanduser().resolve())
    except (FileNotFoundError, ValueError, RuntimeError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
