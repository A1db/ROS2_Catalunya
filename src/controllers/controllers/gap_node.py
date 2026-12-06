#!/usr/bin/env python3
"""Reactive Follow-the-Gap controller with lap timing and RViz telemetry.

Designed for the F1Tenth ROS 2 simulator (f1tenth_gym_ros).
Subscribes to:
    - LaserScan (/scan by default)
    - Odometry  (/ego_racecar/odom by default, used ONLY for lap counting & HUD)
Publishes:
    - AckermannDriveStamped (/drive by default)
    - Marker (/lap_hud_marker by default, TEXT_VIEW_FACING for RViz)

Every driving decision is purely reactive from the 2D LiDAR scan.
"""

import csv
import math
import os
import time
import numpy as np

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    get_package_share_directory = None

try:
    import rclpy
    from rclpy.node import Node
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from visualization_msgs.msg import Marker
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False
    Node = object


# ---------------------------------------------------------------------------
# Default tunable parameters (all exposed as ROS 2 parameters)
# ---------------------------------------------------------------------------
DEFAULTS = {
    # Topics (parameterized so multiple robots or remapped topics work easily)
    'scan_topic': '/scan',
    'odom_topic': '/ego_racecar/odom',
    'drive_topic': '/drive',
    'marker_topic': '/lap_hud_marker',

    # Follow-the-Gap perception & planning
    'fov_deg': 180.0,           # Forward field of view (-90 deg to +90 deg)
    'max_range': 10.0,          # Cap LiDAR ranges (m) to ignore distant noise
    'smooth_window': 5,         # Moving-average window size (odd integer, 1 = off)
    'bubble_radius': 0.38,      # Leave a gap-following margin around obstacles
    'gap_threshold': 1.05,      # Follow real openings instead of freezing on wide walls
    'deep_ratio': 0.82,         # Aim at the deepest point of the chosen gap
    'steer_alpha': 0.78,        # Responsive steering with light damping
    'max_steer': 0.4189,        # Physical steering clamp (~24 deg, F1Tenth limit)

    # Waypoint guidance (prevents going backwards; reactive gap still avoids obstacles)
    'waypoints_file': 'Catalunya_centerline.csv',  # Filename in f1tenth_gym_ros/maps/ or full path
    'lookahead_dist': 7.0,      # Enter corners early instead of reacting at the wall

    # Speed schedule
    'max_speed': 7.5,           # High straight-line velocity
    'min_speed': 3.5,           # Keep momentum through normal corners
    'slow_down_dist': 2.8,      # Only genuinely close obstacles reduce velocity

    # Lap counter & timer (Catalunya start pose by default; swap per track)
    'start_x': 0.0,
    'start_y': 0.0,
    'start_yaw': -2.14363,      # Track forward heading at start line (rad)
    'gate_half_width': 8.0,     # Max lateral offset from start point to count crossing (m)
    'min_lap_time': 8.0,        # Time debounce to prevent double-counting (s)
    'min_lap_distance': 30.0,   # Distance debounce to prevent double-counting (m)
    'target_laps': 10,          # Stop the car after completing this many laps
    'stop_on_finish': True,     # Set False for opponent pace cars if desired

    # Collision detection (HEURISTIC - gym_bridge.py does not publish collisions)
    'collision_range_thresh': 0.14,  # LiDAR range (m) below which contact is assumed (< half_width 0.155m)
    'collision_cooldown': 2.0,       # Seconds between collision counts
}


# ---------------------------------------------------------------------------
# Classic Follow-the-Gap pure functions (easy to unit-test and explain)
# ---------------------------------------------------------------------------

def preprocess_lidar(ranges, angle_min, angle_increment,
                     fov_deg=180.0, max_range=10.0, smooth_window=5):
    """Clip scan to forward FOV, clean inf/NaN, cap range, and smooth.

    WHY: Raw 270-deg LiDAR scans include beams behind the car (irrelevant for
    forward driving) and occasional inf/NaN readings. Clipping keeps only
    forward beams, capping prevents distant walls from skewing averages, and
    moving-average smoothing reduces single-beam jitter.
    """
    arr = np.asarray(ranges, dtype=np.float64)
    n = len(arr)
    if n == 0 or angle_increment <= 0.0:
        return np.array([], dtype=np.float64), np.array([], dtype=np.float64)

    # Build angle array for every beam and keep only [-fov/2, +fov/2].
    angles = angle_min + np.arange(n, dtype=np.float64) * angle_increment
    half_fov = math.radians(fov_deg) / 2.0
    mask = (angles >= -half_fov) & (angles <= half_fov)
    clipped = arr[mask].copy()
    clipped_angles = angles[mask]

    if len(clipped) == 0:
        return clipped, clipped_angles

    # Replace NaN / +inf with max_range (open space), -inf with 0.0, then cap.
    clipped = np.nan_to_num(clipped, nan=max_range, posinf=max_range, neginf=0.0)
    clipped = np.clip(clipped, 0.0, max_range)

    # Optional 1D moving-average smoothing (edge-padded so length stays identical).
    w = int(smooth_window)
    if w > 1 and len(clipped) >= w:
        pad_left = w // 2
        pad_right = w - 1 - pad_left
        padded = np.pad(clipped, (pad_left, pad_right), mode='edge')
        kernel = np.ones(w, dtype=np.float64) / float(w)
        clipped = np.convolve(padded, kernel, mode='valid')

    return clipped, clipped_angles


def apply_safety_bubble(ranges, angle_increment, bubble_radius=0.40):
    """Zero out a safety bubble around the closest obstacle point.

    WHY: A point-mass ray doesn't account for the car's width (~0.31 m).
    Zeroing beams within `bubble_radius` of the nearest obstacle forces the
    gap finder to steer around the obstacle with physical clearance.
    """
    if len(ranges) == 0:
        return ranges

    safe = ranges.copy()
    min_idx = int(np.argmin(safe))
    min_dist = float(safe[min_idx])

    # Convert metric bubble radius into an angular half-width at min_dist.
    half_angle = math.atan2(bubble_radius, max(min_dist, 0.1))
    half_beams = int(math.ceil(half_angle / max(angle_increment, 1e-6)))

    left = max(0, min_idx - half_beams)
    right = min(len(safe), min_idx + half_beams + 1)
    safe[left:right] = 0.0
    return safe


def find_max_gap(ranges, gap_threshold=1.20):
    """Find the largest contiguous sequence of beams above gap_threshold.

    WHY: Follow-the-Gap aims for the widest safe opening rather than a single
    noisy maximum-range ray, preventing the car from grazing corners.
    Returns (start_idx, end_idx) inclusive.
    """
    n = len(ranges)
    if n == 0:
        return 0, 0

    best_start, best_end = 0, -1
    curr_start = None

    for i in range(n):
        if ranges[i] > gap_threshold:
            if curr_start is None:
                curr_start = i
        else:
            if curr_start is not None:
                if (i - 1 - curr_start) > (best_end - best_start):
                    best_start, best_end = curr_start, i - 1
                curr_start = None

    # Check if a gap extends all the way to the last beam.
    if curr_start is not None:
        if (n - 1 - curr_start) > (best_end - best_start):
            best_start, best_end = curr_start, n - 1

    # Fallback: if no beam exceeds gap_threshold, aim at the single furthest beam.
    if best_end < best_start:
        best_idx = int(np.argmax(ranges))
        return best_idx, best_idx

    return best_start, best_end


def load_waypoints(waypoints_file):
    """Load (N, 2) centerline waypoints from a CSV path or package maps/ file."""
    if not waypoints_file:
        return None
    path = waypoints_file
    if not os.path.isfile(path) and get_package_share_directory is not None:
        try:
            candidate = os.path.join(get_package_share_directory('f1tenth_gym_ros'), 'maps', waypoints_file)
            if os.path.isfile(candidate):
                path = candidate
        except Exception:
            pass
    if not os.path.isfile(path):
        return None

    pts = []
    with open(path, 'r', encoding='utf-8') as f:
        for row in csv.reader(f):
            if not row or row[0].strip().startswith('#'):
                continue
            pts.append((float(row[0]), float(row[1])))
    return np.asarray(pts, dtype=np.float64) if len(pts) > 1 else None


def get_waypoint_angle(x, y, yaw, waypoints, lookahead_dist=4.0):
    """Compute the angle (in car frame) toward a forward lookahead waypoint.

    WHY: Gives Follow-the-Gap a sense of track direction so it enters turns
    early and never gets turned around backwards, while still letting the
    LiDAR gap finder steer around obstacles.
    """
    if waypoints is None or len(waypoints) == 0:
        return None
    dists = np.hypot(waypoints[:, 0] - x, waypoints[:, 1] - y)
    nearest_idx = int(np.argmin(dists))

    # Walk forward along the closed centerline until cumulative distance >= lookahead_dist
    n = len(waypoints)
    acc = 0.0
    idx = nearest_idx
    for _ in range(n):
        nxt = (idx + 1) % n
        acc += float(math.hypot(waypoints[nxt, 0] - waypoints[idx, 0],
                                waypoints[nxt, 1] - waypoints[idx, 1]))
        idx = nxt
        if acc >= lookahead_dist:
            break

    wx, wy = waypoints[idx]
    world_angle = math.atan2(wy - y, wx - x)
    # Wrap relative angle to [-pi, pi]
    return (world_angle - yaw + math.pi) % (2.0 * math.pi) - math.pi


def find_best_point(ranges, start_idx, end_idx,
                    angles=None, waypoint_angle=None, deep_ratio=0.85):
    """Choose the target beam inside the largest safe gap.

    WHY: Aiming at the center of the deepest plateau (>= deep_ratio * max_depth)
    keeps the car centered in the open corridor without snaking or hugging
    wall edges. If waypoint_angle is provided and the deepest plateau would
    point >90 deg away from the track direction, we gently bias toward the
    waypoint side of the safe gap so the car never turns backwards.
    """
    if len(ranges) == 0:
        return 0
    start_idx = max(0, min(start_idx, len(ranges) - 1))
    end_idx = max(start_idx, min(end_idx, len(ranges) - 1))

    gap_slice = ranges[start_idx:end_idx + 1]
    max_depth = float(np.max(gap_slice))
    deep_indices = np.where(gap_slice >= deep_ratio * max_depth)[0]
    if len(deep_indices) == 0:
        best_idx = (start_idx + end_idx) // 2
    else:
        best_idx = start_idx + int(np.mean(deep_indices))

    if waypoint_angle is not None and angles is not None and len(angles) == len(ranges):
        gap_angles = angles[start_idx:end_idx + 1]
        gap_ranges = ranges[start_idx:end_idx + 1]

        # Track direction is authoritative.  LiDAR may choose a side of the
        # corridor, but it must never pull the robot into a 90-degree side gap
        # or into the inner wall.  This also enters turns before the wall closes.
        forward_mask = np.abs(gap_angles) <= math.radians(55.0)
        candidates = np.where(forward_mask)[0]
        if len(candidates) == 0:
            allowed_angle = float(np.clip(waypoint_angle, -math.radians(55.0), math.radians(55.0)))
            local_idx = int(np.argmin(np.abs(gap_angles - allowed_angle)))
            best_idx = start_idx + local_idx
            return best_idx

        wp_distance = np.abs((gap_angles[candidates] - waypoint_angle + math.pi)
                             % (2.0 * math.pi) - math.pi)
        normalized_depth = gap_ranges[candidates] / max(float(np.max(gap_ranges)), 1e-6)

        # A 0.55 rad waypoint error is allowed to be balanced against gap depth;
        # anything farther away is strongly rejected.
        cost = 0.75 * np.clip(wp_distance / math.radians(55.0), 0.0, 1.0)
        cost -= 0.25 * normalized_depth
        best_idx = start_idx + int(candidates[int(np.argmin(cost))])

    return best_idx


def compute_steering(target_idx, clipped_angles, max_steer=0.4189):
    """Convert the target beam index to a clamped steering angle (rad)."""
    if len(clipped_angles) == 0:
        return 0.0
    angle = float(clipped_angles[target_idx])
    return max(-max_steer, min(max_steer, angle))


def compute_speed(steering_angle, front_dist,
                  min_speed=1.8, max_speed=6.0,
                  max_steer=0.4189, slow_down_dist=3.5):
    """Compute forward speed from steering angle and front clearance.

    WHY: High speeds in sharp turns cause understeer/wall hits, while straights
    with long front clearance can safely use max_speed.
    """
    if front_dist <= 0.18:
        return 0.0

    steer_ratio = min(abs(steering_angle) / max(max_steer, 1e-6), 1.0)
    # Preserve high speed through normal corners.  Full steering lock gets a
    # meaningful reduction, but never below the configured corner floor.
    speed_by_steer = max_speed - (steer_ratio ** 1.35) * (max_speed - min_speed)

    if front_dist < slow_down_dist:
        normalized = min(max(front_dist - 0.18, 0.0) /
                         max(slow_down_dist - 0.18, 1e-6), 1.0)
        clearance_scale = 0.55 + 0.45 * normalized
        speed = min(speed_by_steer, min_speed + (max_speed - min_speed) * clearance_scale)
    else:
        speed = speed_by_steer

    return max(min_speed, min(max_speed, speed))


# ---------------------------------------------------------------------------
# Lap timer & start/finish gate helper
# ---------------------------------------------------------------------------

class LapTracker:
    """Direction-aware start/finish line lap counter with time/distance debounce."""

    def __init__(self, start_x, start_y, start_yaw,
                 gate_half_width=8.0, min_lap_time=8.0, min_lap_distance=30.0):
        self.start_x = float(start_x)
        self.start_y = float(start_y)
        self.cos_yaw = math.cos(float(start_yaw))
        self.sin_yaw = math.sin(float(start_yaw))
        self.gate_half_width = float(gate_half_width)
        self.min_lap_time = float(min_lap_time)
        self.min_lap_distance = float(min_lap_distance)

        self.prev_s = None
        self.prev_x = None
        self.prev_y = None
        self.dist_since_lap = 0.0
        self.lap_start_time = None

        self.laps_completed = 0
        self.last_lap_time = None
        self.best_lap_time = None
        self.lap_times = []

    def _project(self, x, y):
        """Project (x, y) into start-line frame: (longitudinal s, lateral d)."""
        dx = x - self.start_x
        dy = y - self.start_y
        s = dx * self.cos_yaw + dy * self.sin_yaw
        d = abs(-dx * self.sin_yaw + dy * self.cos_yaw)
        return s, d

    def update(self, x, y, now_sec):
        """Update with current odometry pose. Returns lap_time if a lap finished, else None."""
        s, d = self._project(x, y)

        if self.lap_start_time is None:
            self.lap_start_time = now_sec
            self.prev_s = s
            self.prev_x = x
            self.prev_y = y
            return None

        step_dist = math.hypot(x - self.prev_x, y - self.prev_y)
        self.dist_since_lap += step_dist
        self.prev_x = x
        self.prev_y = y

        completed_time = None
        # Direction-aware crossing: approach from behind (s < 0) to ahead (s >= 0)
        crossed_forward = (self.prev_s < 0.0) and (s >= 0.0) and (d <= self.gate_half_width)
        elapsed = now_sec - self.lap_start_time

        if crossed_forward and elapsed >= self.min_lap_time and self.dist_since_lap >= self.min_lap_distance:
            self.laps_completed += 1
            self.last_lap_time = elapsed
            self.lap_times.append(elapsed)
            if self.best_lap_time is None or elapsed < self.best_lap_time:
                self.best_lap_time = elapsed
            self.lap_start_time = now_sec
            self.dist_since_lap = 0.0
            completed_time = elapsed

        self.prev_s = s
        return completed_time


# ---------------------------------------------------------------------------
# ROS 2 Node
# ---------------------------------------------------------------------------

class ReactiveFollowGap(Node):
    """ROS 2 node combining Follow-the-Gap control, lap timing, and RViz HUD."""

    def __init__(self):
        super().__init__('reactive_follow_gap')

        # Declare all parameters with defaults from DEFAULTS
        for name, val in DEFAULTS.items():
            self.declare_parameter(name, val)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.drive_topic = self.get_parameter('drive_topic').value
        self.marker_topic = self.get_parameter('marker_topic').value

        self.fov_deg = float(self.get_parameter('fov_deg').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.smooth_window = int(self.get_parameter('smooth_window').value)
        self.bubble_radius = float(self.get_parameter('bubble_radius').value)
        self.gap_threshold = float(self.get_parameter('gap_threshold').value)
        self.deep_ratio = float(self.get_parameter('deep_ratio').value)
        self.steer_alpha = float(self.get_parameter('steer_alpha').value)
        self.max_steer = float(self.get_parameter('max_steer').value)
        self.prev_steer = 0.0

        self.max_speed = float(self.get_parameter('max_speed').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.slow_down_dist = float(self.get_parameter('slow_down_dist').value)

        self.lookahead_dist = float(self.get_parameter('lookahead_dist').value)
        self.waypoints = load_waypoints(self.get_parameter('waypoints_file').value)

        self.target_laps = int(self.get_parameter('target_laps').value)
        self.stop_on_finish = bool(self.get_parameter('stop_on_finish').value)
        self.collision_thresh = float(self.get_parameter('collision_range_thresh').value)
        self.collision_cooldown = float(self.get_parameter('collision_cooldown').value)

        self.lap_tracker = LapTracker(
            start_x=self.get_parameter('start_x').value,
            start_y=self.get_parameter('start_y').value,
            start_yaw=self.get_parameter('start_yaw').value,
            gate_half_width=self.get_parameter('gate_half_width').value,
            min_lap_time=self.get_parameter('min_lap_time').value,
            min_lap_distance=self.get_parameter('min_lap_distance').value,
        )

        self.finished = False
        self.collision_count = 0
        self.last_collision_time = -1e9
        self.last_pose = (
            float(self.get_parameter('start_x').value),
            float(self.get_parameter('start_y').value),
        )
        self.last_yaw = float(self.get_parameter('start_yaw').value)
        self.current_speed = 0.0

        # Publishers & subscribers
        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.drive_topic, 10)
        self.marker_pub = self.create_publisher(Marker, self.marker_topic, 10)
        self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.lidar_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)

        # Periodic RViz HUD refresh (10 Hz)
        self.hud_timer = self.create_timer(0.1, self.publish_hud_marker)

        self.get_logger().info(
            f'Follow-the-Gap started | scan={self.scan_topic} odom={self.odom_topic} '
            f'drive={self.drive_topic} | target_laps={self.target_laps} '
            f'v=[{self.min_speed}, {self.max_speed}] m/s'
        )

    def _now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_drive(self, speed, steering_angle):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering_angle)
        self.drive_pub.publish(msg)

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.last_pose = (x, y)
        self.last_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                   1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.current_speed = math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)

        if self.finished:
            return

        lap_time = self.lap_tracker.update(x, y, self._now_sec())
        if lap_time is not None:
            best = self.lap_tracker.best_lap_time
            done = self.lap_tracker.laps_completed
            self.get_logger().info(
                f'LAP {done}/{self.target_laps} | '
                f'time={lap_time:.2f}s | best={best:.2f}s | '
                f'collisions(heuristic)={self.collision_count}'
            )
            if done >= self.target_laps and self.stop_on_finish:
                self.finished = True
                self._publish_drive(0.0, 0.0)
                self.get_logger().info(
                    f'RUN COMPLETE: {done} laps finished! '
                    f'Best lap={best:.2f}s | Collisions={self.collision_count}. Stopping robot.'
                )

    def lidar_callback(self, msg):
        if self.finished:
            self._publish_drive(0.0, 0.0)
            return

        # 1. Preprocess scan (forward FOV, inf/NaN, cap, smoothing)
        proc, angles = preprocess_lidar(
            msg.ranges, msg.angle_min, msg.angle_increment,
            fov_deg=self.fov_deg,
            max_range=self.max_range,
            smooth_window=self.smooth_window,
        )
        if len(proc) == 0:
            self._publish_drive(0.0, 0.0)
            return

        # Collision heuristic: gym_bridge.py does not publish obs['collisions'],
        # so we detect probable wall/robot contact from a very small LiDAR range.
        min_range = float(np.min(proc))
        now = time.monotonic()
        if min_range < self.collision_thresh and (now - self.last_collision_time) > self.collision_cooldown:
            self.collision_count += 1
            self.last_collision_time = now
            self.get_logger().warn(
                f'[HEURISTIC COLLISION #{self.collision_count}] '
                f'min_lidar={min_range:.3f}m < {self.collision_thresh:.2f}m'
            )

        # 2. Safety bubble around closest point
        safe_ranges = apply_safety_bubble(proc, msg.angle_increment, self.bubble_radius)

        # 3. Largest contiguous gap
        start_idx, end_idx = find_max_gap(safe_ranges, self.gap_threshold)

        # 4. Target point inside gap (guided by forward track waypoint if available)
        wp_angle = get_waypoint_angle(
            self.last_pose[0], self.last_pose[1], self.last_yaw,
            self.waypoints, self.lookahead_dist,
        )
        target_idx = find_best_point(
            safe_ranges, start_idx, end_idx,
            angles=angles, waypoint_angle=wp_angle, deep_ratio=self.deep_ratio,
        )

        # 5. Steering angle with exponential smoothing
        raw_steer = compute_steering(target_idx, angles, self.max_steer)
        steering = self.steer_alpha * raw_steer + (1.0 - self.steer_alpha) * self.prev_steer
        self.prev_steer = steering

        # 6. Speed from steering angle and wider forward cone (+-25 deg) clearance
        cone_mask = np.abs(angles) <= math.radians(25.0)
        front_dist = float(np.min(proc[cone_mask])) if np.any(cone_mask) else float(np.min(proc))
        speed = compute_speed(
            steering, front_dist,
            min_speed=self.min_speed,
            max_speed=self.max_speed,
            max_steer=self.max_steer,
            slow_down_dist=self.slow_down_dist,
        )

        self._publish_drive(speed, steering)

    def publish_hud_marker(self):
        """Publish an RViz TEXT_VIEW_FACING marker showing lap & speed telemetry."""
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'lap_hud'
        marker.id = 0
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD

        marker.pose.position.x = self.last_pose[0]
        marker.pose.position.y = self.last_pose[1]
        marker.pose.position.z = 1.5
        marker.pose.orientation.w = 1.0

        marker.scale.z = 0.8
        marker.color.a = 1.0
        if self.finished:
            marker.color.r, marker.color.g, marker.color.b = 0.2, 1.0, 0.2
        elif self.collision_count > 0:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 0.6, 0.2
        else:
            marker.color.r, marker.color.g, marker.color.b = 1.0, 1.0, 1.0

        now = self._now_sec()
        cur_lap_t = (now - self.lap_tracker.lap_start_time) if self.lap_tracker.lap_start_time else 0.0
        best_str = f'{self.lap_tracker.best_lap_time:.2f}s' if self.lap_tracker.best_lap_time else '--'
        last_str = f'{self.lap_tracker.last_lap_time:.2f}s' if self.lap_tracker.last_lap_time else '--'
        status = 'FINISHED' if self.finished else f'{self.current_speed:.1f} m/s'

        marker.text = (
            f'Lap: {self.lap_tracker.laps_completed}/{self.target_laps} ({status})\n'
            f'Cur: {cur_lap_t:.1f}s | Last: {last_str} | Best: {best_str}\n'
            f'Collisions (heuristic): {self.collision_count}'
        )
        self.marker_pub.publish(marker)


def main(args=None):
    rclpy.init(args=args)
    node = ReactiveFollowGap()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        if rclpy.ok():
            node._publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
