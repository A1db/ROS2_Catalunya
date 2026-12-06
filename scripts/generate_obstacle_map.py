#!/usr/bin/env python3
"""Generate a copy of a ROS occupancy-grid map PNG+YAML with 5 static obstacles.

WHY: f1tenth_gym ray-casts LiDAR against the map PNG image. Drawing dark
(occupied, value=0) obstacles into a COPY of the map PNG lets us test static
obstacle avoidance without ever modifying the original clean track map.

Usage:
    python3 scripts/generate_obstacle_map.py
    python3 scripts/generate_obstacle_map.py --output-name Catalunya_5obs
"""

import argparse
import csv
import math
import os
import yaml
import numpy as np
from PIL import Image, ImageDraw


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MAPS_DIR = os.path.join(REPO_ROOT, 'src', 'f1tenth_gym_ros', 'maps')


def world_to_pixel(wx, wy, origin_x, origin_y, resolution, img_height):
    """Convert world (x, y) in meters to PNG pixel (px, py).

    ROS map_server / f110_gym places (origin_x, origin_y) at the bottom-left
    corner of the image, whereas PNG row 0 is at the top.
    """
    px = int(round((wx - origin_x) / resolution))
    py = img_height - 1 - int(round((wy - origin_y) / resolution))
    return px, py


def load_centerline(csv_path):
    """Load (x, y) centerline waypoints from a CSV file."""
    pts = []
    with open(csv_path, 'r', encoding='utf-8') as f:
        for row in csv.reader(f):
            if not row or row[0].strip().startswith('#'):
                continue
            pts.append((float(row[0]), float(row[1])))
    return pts


def default_obstacles_from_centerline(centerline, radius_m=0.28, lateral_offset_m=0.55):
    """Place 5 alternating left/right obstacles at 15%, 32%, 50%, 68%, 85% of the lap.

    WHY: Alternating lateral offsets keep the track passable (~1.3m+ clear side)
    while forcing Follow-the-Gap to actively steer around each obstacle.
    """
    n = len(centerline)
    fractions = [0.15, 0.32, 0.50, 0.68, 0.85]
    obstacles = []
    for k, frac in enumerate(fractions):
        idx = int(frac * n) % n
        next_idx = (idx + 1) % n
        x, y = centerline[idx]
        nx, ny = centerline[next_idx]
        yaw = math.atan2(ny - y, nx - x)
        # Left normal = (-sin(yaw), cos(yaw)); alternate left (+1) and right (-1)
        side = 1.0 if (k % 2 == 0) else -1.0
        ox = x + side * lateral_offset_m * (-math.sin(yaw))
        oy = y + side * lateral_offset_m * math.cos(yaw)
        obstacles.append((round(ox, 3), round(oy, 3), radius_m))
    return obstacles


def main():
    parser = argparse.ArgumentParser(description='Draw 5 static obstacles into a copy of a map PNG.')
    parser.add_argument('--map-yaml', default=os.path.join(MAPS_DIR, 'Catalunya_map.yaml'),
                        help='Input clean map YAML file (never overwritten).')
    parser.add_argument('--centerline', default=os.path.join(MAPS_DIR, 'Catalunya_centerline.csv'),
                        help='Centerline CSV used to place default obstacles.')
    parser.add_argument('--output-name', default='Catalunya_5obs',
                        help='Output basename (creates <name>.png and <name>.yaml in maps dir).')
    parser.add_argument('--radius', type=float, default=0.28,
                        help='Obstacle radius in meters.')
    parser.add_argument('--offset', type=float, default=0.55,
                        help='Lateral offset from centerline in meters.')
    args = parser.parse_args()

    with open(args.map_yaml, 'r', encoding='utf-8') as f:
        map_meta = yaml.safe_load(f)

    map_dir = os.path.dirname(os.path.abspath(args.map_yaml))
    src_img_path = os.path.join(map_dir, map_meta['image'])
    resolution = float(map_meta['resolution'])
    origin_x, origin_y = float(map_meta['origin'][0]), float(map_meta['origin'][1])

    img = Image.open(src_img_path).convert('L')
    width, height = img.size

    # Configurable obstacle list: [(world_x, world_y, radius_m), ...]
    centerline = load_centerline(args.centerline)
    obstacles = default_obstacles_from_centerline(
        centerline, radius_m=args.radius, lateral_offset_m=args.offset
    )

    draw = ImageDraw.Draw(img)
    arr_before = np.asarray(img)

    print(f'Loaded {src_img_path} ({width}x{height}, res={resolution} m/px)')
    for i, (wx, wy, rad_m) in enumerate(obstacles, start=1):
        px, py = world_to_pixel(wx, wy, origin_x, origin_y, resolution, height)
        rad_px = max(1, int(round(rad_m / resolution)))
        if not (0 <= px < width and 0 <= py < height):
            raise ValueError(f'Obstacle {i} ({wx}, {wy}) -> pixel ({px}, {py}) is outside image!')
        pixel_val = int(arr_before[py, px])
        print(f'  Obstacle {i}: world=({wx:.2f}, {wy:.2f}) m, r={rad_m:.2f} m '
              f'-> pixel=({px}, {py}), r={rad_px} px (was {pixel_val})')
        draw.ellipse([px - rad_px, py - rad_px, px + rad_px, py + rad_px], fill=0)

    out_png_name = f'{args.output_name}.png'
    out_png_path = os.path.join(map_dir, out_png_name)
    out_yaml_path = os.path.join(map_dir, f'{args.output_name}.yaml')

    img.save(out_png_path)
    out_meta = dict(map_meta)
    out_meta['image'] = out_png_name
    with open(out_yaml_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(out_meta, f, sort_keys=False)

    print(f'Saved: {out_png_path}')
    print(f'Saved: {out_yaml_path}')


if __name__ == '__main__':
    main()
