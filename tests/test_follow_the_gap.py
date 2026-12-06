#!/usr/bin/env python3
"""Unit tests for Follow-the-Gap, LapTracker, and map obstacle utilities."""

import math
import os
import sys
import unittest
import numpy as np

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, 'src', 'controllers'))
sys.path.insert(0, os.path.join(REPO_ROOT, 'scripts'))

from controllers.gap_node import (
    LapTracker,
    apply_safety_bubble,
    compute_speed,
    compute_steering,
    extend_disparities,
    find_best_point,
    find_max_gap,
    preprocess_lidar,
)
from generate_obstacle_map import world_to_pixel
from compute_start_poses import load_centerline, pose_at_distance


class TestFollowTheGap(unittest.TestCase):
    def test_preprocess_lidar_clips_cleans_and_caps(self):
        # 5 beams from -135 deg to +135 deg (step 67.5 deg)
        angle_min = -math.radians(135.0)
        angle_inc = math.radians(67.5)
        raw = [1.0, float('nan'), float('inf'), 25.0, 2.0]
        proc, angles = preprocess_lidar(raw, angle_min, angle_inc,
                                        fov_deg=180.0, max_range=10.0, smooth_window=1)
        # Only -67.5, 0, +67.5 deg fall inside [-90, +90]
        self.assertEqual(len(proc), 3)
        self.assertEqual(len(angles), 3)
        np.testing.assert_allclose(proc, [10.0, 10.0, 10.0])

    def test_extend_disparities_extends_near_distance(self):
        ranges = np.array([1.0, 1.0, 5.0, 5.0, 5.0])
        ext = extend_disparities(ranges, angle_increment=0.1, disparity_thresh=0.5, extend_radius=0.15)
        self.assertAlmostEqual(ext[2], 1.0)
        self.assertAlmostEqual(ext[3], 1.0)
        self.assertAlmostEqual(ext[4], 5.0)

    def test_apply_safety_bubble_zeros_neighbors(self):
        ranges = np.array([5.0, 5.0, 1.0, 5.0, 5.0, 5.0])
        safe = apply_safety_bubble(ranges, angle_increment=0.1, bubble_radius=0.2)
        self.assertEqual(safe[2], 0.0)
        self.assertEqual(safe[0], 0.0)
        self.assertEqual(safe[4], 0.0)
        self.assertEqual(safe[5], 5.0)

    def test_find_max_gap_and_best_point(self):
        ranges = np.array([0.5, 2.0, 3.0, 0.0, 4.0, 4.0, 4.0, 4.0, 0.2])
        s, e = find_max_gap(ranges, gap_threshold=1.2)
        self.assertEqual((s, e), (4, 7))
        self.assertEqual(find_best_point(ranges, s, e), 5)

    def test_find_max_gap_fallback_when_all_blocked(self):
        ranges = np.array([0.2, 0.8, 0.4])
        s, e = find_max_gap(ranges, gap_threshold=1.2)
        self.assertEqual((s, e), (1, 1))

    def test_compute_steering_clamps(self):
        angles = np.array([-0.8, 0.0, 0.8])
        self.assertAlmostEqual(compute_steering(0, angles, max_steer=0.4), -0.4)
        self.assertAlmostEqual(compute_steering(2, angles, max_steer=0.4), 0.4)

    def test_compute_speed_slower_in_turns_and_near_obstacles(self):
        straight = compute_speed(0.0, front_dist=8.0, min_speed=1.5, max_speed=6.0,
                                 max_steer=0.4, slow_down_dist=3.5)
        turn = compute_speed(0.4, front_dist=8.0, min_speed=1.5, max_speed=6.0,
                             max_steer=0.4, slow_down_dist=3.5)
        close = compute_speed(0.0, front_dist=1.5, min_speed=1.5, max_speed=8.0,
                              max_steer=0.4, slow_down_dist=2.8)
        emergency = compute_speed(0.0, front_dist=0.15, min_speed=1.5, max_speed=8.0,
                                  max_steer=0.4, slow_down_dist=2.8)
        self.assertAlmostEqual(straight, 6.0)
        self.assertLess(turn, straight)
        self.assertGreater(close, 4.0)
        self.assertEqual(emergency, 0.0)

    def test_waypoint_bias_never_selects_a_reverse_gap(self):
        ranges = np.array([5.0, 5.0, 5.0, 0.2, 0.2, 4.0, 5.0])
        angles = np.linspace(-math.pi / 2, math.pi / 2, len(ranges))
        target = find_best_point(ranges, 5, 6, angles=angles,
                                 waypoint_angle=math.radians(-20.0), deep_ratio=0.82)
        self.assertLessEqual(abs(angles[target]), math.radians(90.0) + 1e-6)


class TestLapTracker(unittest.TestCase):
    def test_forward_crossing_and_debounce(self):
        tracker = LapTracker(0.0, 0.0, 0.0, gate_half_width=5.0,
                             min_lap_time=5.0, min_lap_distance=10.0)
        # Start at s=0
        self.assertIsNone(tracker.update(0.0, 0.0, 0.0))
        # Move forward 12 m, then loop behind start line
        self.assertIsNone(tracker.update(6.0, 0.0, 2.0))
        self.assertIsNone(tracker.update(-1.0, 0.0, 10.0))
        # Cross forward -> Lap 1
        lap_t = tracker.update(0.5, 0.0, 11.0)
        self.assertIsNotNone(lap_t)
        self.assertAlmostEqual(lap_t, 11.0)
        self.assertEqual(tracker.laps_completed, 1)

        # Immediate wobble back and forth must be debounced
        self.assertIsNone(tracker.update(-0.2, 0.0, 11.5))
        self.assertIsNone(tracker.update(0.2, 0.0, 12.0))
        self.assertEqual(tracker.laps_completed, 1)


class TestMapAndPoses(unittest.TestCase):
    def test_world_to_pixel_origin(self):
        px, py = world_to_pixel(-91.9075, -75.7528, -91.9075, -75.7528, 0.06016, 2000)
        self.assertEqual((px, py), (0, 1999))

    def test_centerline_poses_spacing(self):
        csv_path = os.path.join(REPO_ROOT, 'src', 'f1tenth_gym_ros', 'maps', 'Catalunya_centerline.csv')
        pts = load_centerline(csv_path)
        x0, y0, _ = pose_at_distance(pts, 0.0)
        x1, y1, _ = pose_at_distance(pts, 5.0)
        self.assertAlmostEqual(math.hypot(x1 - x0, y1 - y0), 5.0, delta=0.05)


if __name__ == '__main__':
    unittest.main()
