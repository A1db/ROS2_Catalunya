#!/usr/bin/env python3
"""Compute consecutive start poses spaced along a track centerline CSV.

WHY: For the multi-agent overtaking challenge, the ego car starts at s=0 and
3 slower opponent cars start 5 m, 10 m, and 15 m ahead along the centerline.
"""

import argparse
import csv
import math
import os


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CSV = os.path.join(REPO_ROOT, 'src', 'f1tenth_gym_ros', 'maps', 'Catalunya_centerline.csv')


def load_centerline(csv_path):
    pts = []
    with open(csv_path, 'r', encoding='utf-8') as f:
        for row in csv.reader(f):
            if not row or row[0].strip().startswith('#'):
                continue
            pts.append((float(row[0]), float(row[1])))
    return pts


def pose_at_distance(centerline, target_s):
    """Interpolate (x, y, yaw) at arc-length target_s (m) along centerline."""
    if target_s <= 0.0:
        x0, y0 = centerline[0]
        x1, y1 = centerline[1]
        return x0, y0, math.atan2(y1 - y0, x1 - x0)

    cum_s = 0.0
    n = len(centerline)
    for i in range(n - 1):
        x0, y0 = centerline[i]
        x1, y1 = centerline[i + 1]
        seg = math.hypot(x1 - x0, y1 - y0)
        if cum_s + seg >= target_s and seg > 1e-9:
            t = (target_s - cum_s) / seg
            x = x0 + t * (x1 - x0)
            y = y0 + t * (y1 - y0)
            yaw = math.atan2(y1 - y0, x1 - x0)
            return x, y, yaw
        cum_s += seg

    x0, y0 = centerline[-2]
    x1, y1 = centerline[-1]
    return x1, y1, math.atan2(y1 - y0, x1 - x0)


def main():
    parser = argparse.ArgumentParser(description='Compute 5m-spaced start poses along centerline.')
    parser.add_argument('--centerline', default=DEFAULT_CSV)
    parser.add_argument('--spacing', type=float, default=5.0, help='Spacing in meters.')
    parser.add_argument('--count', type=int, default=4, help='Total robots (1 ego + N-1 opponents).')
    args = parser.parse_args()

    pts = load_centerline(args.centerline)
    for idx in range(args.count):
        s = idx * args.spacing
        x, y, yaw = pose_at_distance(pts, s)
        label = 'ego' if idx == 0 else f'opp{idx}'
        print(f'{label} (s={s:.1f}m): x={x:.5f}, y={y:.5f}, yaw={yaw:.5f}')


if __name__ == '__main__':
    main()
