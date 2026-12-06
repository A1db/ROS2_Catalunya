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
    from sensor_msgs.msg import Image, LaserScan
    from visualization_msgs.msg import Marker
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False
    Node = object

try:
    from controllers.hud import HUD_OK, render as render_hud
except ImportError:
    HUD_OK = False
    render_hud = None


# ---------------------------------------------------------------------------
# Default tunable parameters (all exposed as ROS 2 parameters)
# ---------------------------------------------------------------------------
DEFAULTS = {
    # Topics (parameterized so multiple robots or remapped topics work easily)
    'scan_topic': '/scan',
    'odom_topic': '/ego_racecar/odom',
    'drive_topic': '/drive',
    'marker_topic': '/lap_hud_marker',
    'hud_topic': '/race_hud',

    # Follow-the-Gap perception & planning
    'fov_deg': 180.0,           # Forward field of view (-90 deg to +90 deg)
    'max_range': 12.0,          # Cap LiDAR ranges (m) matching sim scan_range_max
    'smooth_window': 3,         # Light moving-average window (preserves obstacle edges)
    'disparity_thresh': 0.35,   # Min range jump (m) to trigger disparity extension
    'disparity_radius': 0.20,   # Lateral extension radius (m) around obstacle/corner edges
    'bubble_radius': 0.26,      # Safety bubble radius (m) around closest obstacle
    'gap_threshold': 0.85,      # Minimum free-space range (m) for a valid gap (fits passing lanes)
    'deep_ratio': 0.88,         # Aim at the center of the deepest plateau of the gap
    'steer_alpha': 0.50,        # Smooth steering filter (eliminates oscillation)
    'max_steer': 0.4189,        # Physical steering clamp (~24 deg, F1Tenth limit)

    # Waypoint guidance (only used as anti-reverse guard, never overrides obstacle avoidance)
    'waypoints_file': 'Catalunya_centerline.csv',  # Filename in f1tenth_gym_ros/maps/ or full path
    'lookahead_dist': 7.0,

    # Speed schedule
    'max_speed': 11.5,          # High straight-line velocity (m/s)
    'min_speed': 3.2,           # Safe cornering speed floor (m/s)
    'slow_down_dist': 8.0,      # Lookahead braking distance (m) for upcoming corners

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


def extend_disparities(ranges, angle_increment, disparity_thresh=0.35, extend_radius=0.28):
    """Extend closer obstacle/corner distances laterally by extend_radius.

    WHY: Prevents the car's body (~0.31 m wide) from clipping corners or
    obstacles when aiming into an adjacent deeper gap.
    """
    n = len(ranges)
    if n < 2:
        return ranges
    ext = ranges.copy()
    diffs = np.abs(np.diff(ranges))
    disp_indices = np.where(diffs > disparity_thresh)[0]
    inc = max(angle_increment, 1e-6)
    for i in disp_indices:
        d_left = float(ranges[i])
        d_right = float(ranges[i + 1])
        d_near = min(d_left, d_right)
        half_angle = math.atan2(extend_radius, max(d_near, 0.1))
        steps = int(math.ceil(half_angle / inc))
        if d_left < d_right:
            hi = min(n, i + 1 + steps)
            ext[i + 1:hi] = np.minimum(ext[i + 1:hi], d_near)
        else:
            lo = max(0, i + 1 - steps)
            ext[lo:i + 1] = np.minimum(ext[lo:i + 1], d_near)
    return ext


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
    """Find the best contiguous sequence of beams above gap_threshold.

    WHY: Scoring gaps by total free-space area (sum of ranges) rather than
    beam count alone prevents picking a wide, shallow outer wall over a deeper
    corner exit when close to an inside wall.
    Returns (start_idx, end_idx) inclusive.
    """
    n = len(ranges)
    if n == 0:
        return 0, 0

    best_start, best_end = 0, -1
    best_score = -1.0
    curr_start = None

    for i in range(n):
        if ranges[i] > gap_threshold:
            if curr_start is None:
                curr_start = i
        else:
            if curr_start is not None:
                score = float(np.sum(ranges[curr_start:i]))
                if score > best_score:
                    best_score = score
                    best_start, best_end = curr_start, i - 1
                curr_start = None

    # Check if a gap extends all the way to the last beam.
    if curr_start is not None:
        score = float(np.sum(ranges[curr_start:n]))
        if score > best_score:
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
    wall edges. A small waypoint tie-breaker only prevents turning backwards.
    """
    if len(ranges) == 0:
        return 0
    start_idx = max(0, min(start_idx, len(ranges) - 1))
    end_idx = max(start_idx, min(end_idx, len(ranges) - 1))

    gap_slice = ranges[start_idx:end_idx + 1]
    max_depth = float(np.max(gap_slice))
    deep_mask = gap_slice >= deep_ratio * max_depth
    deep_indices = np.where(deep_mask)[0]

    if len(deep_indices) == 0:
        best_idx = (start_idx + end_idx) // 2
    else:
        # Pick the center of the longest contiguous deep plateau so two separate
        # peaks don't average onto an obstacle between them.
        best_s, best_e = int(deep_indices[0]), int(deep_indices[0])
        cur_s = int(deep_indices[0])
        for k in range(1, len(deep_indices)):
            if deep_indices[k] == deep_indices[k - 1] + 1:
                if (int(deep_indices[k]) - cur_s) > (best_e - best_s):
                    best_s, best_e = cur_s, int(deep_indices[k])
            else:
                cur_s = int(deep_indices[k])
        best_idx = start_idx + (best_s + best_e) // 2

    # Anti-reverse guard: if spun >95 deg from track direction, steer toward
    # the gap edge closest to the forward track direction.
    if waypoint_angle is not None and angles is not None and len(angles) == len(ranges):
        if abs(waypoint_angle) > math.radians(95.0):
            gap_angles = angles[start_idx:end_idx + 1]
            wp_dist = np.abs((gap_angles - waypoint_angle + math.pi) % (2.0 * math.pi) - math.pi)
            best_idx = start_idx + int(np.argmin(wp_dist))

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
    # Reduce speed smoothly with steering angle to respect tire grip limits.
    speed_by_steer = max_speed - (steer_ratio ** 0.85) * (max_speed - min_speed)

    if front_dist < slow_down_dist:
        normalized = min(max(front_dist - 0.18, 0.0) /
                         max(slow_down_dist - 0.18, 1e-6), 1.0)
        speed_by_dist = min_speed + (max_speed - min_speed) * (normalized ** 0.85)
        speed = min(speed_by_steer, speed_by_dist)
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
        self.hud_topic = self.get_parameter('hud_topic').value

        self.fov_deg = float(self.get_parameter('fov_deg').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.smooth_window = int(self.get_parameter('smooth_window').value)
        self.disparity_thresh = float(self.get_parameter('disparity_thresh').value)
        self.disparity_radius = float(self.get_parameter('disparity_radius').value)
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
        self.lap_collisions = 0
        self.lap_cols = []
        self.clean_streak = 0
        self.last_collision_time = -1e9
        self.last_pose = (
            float(self.get_parameter('start_x').value),
            float(self.get_parameter('start_y').value),
        )
        self.last_yaw = float(self.get_parameter('start_yaw').value)
        self.current_speed = 0.0
        self.last_speed = 0.0
        self.last_speed_t = None
        self.current_accel = 0.0

        # Publishers & subscribers
        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.drive_topic, 10)
        self.marker_pub = self.create_publisher(Marker, self.marker_topic, 10)
        self.hud_pub = self.create_publisher(Image, self.hud_topic, 1)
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
        now_sec = self._now_sec()
        if self.last_speed_t is not None and (now_sec - self.last_speed_t) > 1e-3:
            raw_accel = (self.current_speed - self.last_speed) / (now_sec - self.last_speed_t)
            self.current_accel = 0.3 * raw_accel + 0.7 * self.current_accel
        self.last_speed = self.current_speed
        self.last_speed_t = now_sec

        if self.finished:
            return

        lap_time = self.lap_tracker.update(x, y, now_sec)
        if lap_time is not None:
            self.lap_cols.append(self.lap_collisions)
            self.clean_streak = 0 if self.lap_collisions else (self.clean_streak + 1)
            self.lap_collisions = 0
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
            self.lap_collisions += 1
            self.last_collision_time = now
            self.get_logger().warn(
                f'[HEURISTIC COLLISION #{self.collision_count}] '
                f'min_lidar={min_range:.3f}m < {self.collision_thresh:.2f}m'
            )

        # 2. Extend obstacle/corner disparities, then apply safety bubble around closest point
        ext_ranges = extend_disparities(
            proc, msg.angle_increment,
            disparity_thresh=self.disparity_thresh,
            extend_radius=self.disparity_radius,
        )
        safe_ranges = apply_safety_bubble(ext_ranges, msg.angle_increment, self.bubble_radius)

        # 3. Largest contiguous gap
        start_idx, end_idx = find_max_gap(safe_ranges, self.gap_threshold)

        # 4. Target point inside gap (anti-reverse guard from waypoint if spun around)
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

        # 6. Speed from steering angle and narrow forward cone (+-5 deg) clearance
        # (+-5 deg avoids hitting 1.1 m side walls on straights before 12 m)
        cone_mask = np.abs(angles) <= math.radians(5.0)
        front_dist = float(np.min(proc[cone_mask])) if np.any(cone_mask) else float(np.min(proc))

        # Wrong-way recovery: if spun >95 deg from track direction, execute a
        # tight low-speed U-turn (or 3-point reverse if facing a wall) instead
        # of accelerating backwards down the track.
        if wp_angle is not None and abs(wp_angle) > math.radians(95.0):
            turn_dir = 1.0 if wp_angle >= 0.0 else -1.0
            if front_dist < 0.65:
                self._publish_drive(-1.2, -turn_dir * self.max_steer)
            else:
                self._publish_drive(1.5, turn_dir * self.max_steer)
            return

        speed = compute_speed(
            steering, front_dist,
            min_speed=self.min_speed,
            max_speed=self.max_speed,
            max_steer=self.max_steer,
            slow_down_dist=self.slow_down_dist,
        )
        # Never freeze permanently against a wall/obstacle during an active run;
        # creep along the selected gap direction to pull clear.
        if speed == 0.0:
            speed = 0.6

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

        if HUD_OK and render_hud is not None:
            hud_state = 'FINISHED' if self.finished else (
                'RUNNING' if self.lap_tracker.lap_start_time is not None else 'WAITING'
            )
            rgb = render_hud(dict(
                laps=self.lap_tracker.laps_completed,
                target=self.target_laps,
                state=hud_state,
                cur_time=cur_lap_t,
                lap_times=self.lap_tracker.lap_times,
                lap_cols=self.lap_cols,
                speed=self.current_speed,
                accel=self.current_accel,
                steer=self.prev_steer,
                v_max=self.max_speed,
                a_max=8.0,
                steer_max=self.max_steer,
                collisions=self.collision_count,
                streak=self.clean_streak,
                mode='FTG',
            ))
            img_msg = Image()
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.height, img_msg.width = rgb.shape[:2]
            img_msg.encoding = 'rgb8'
            img_msg.is_bigendian = False
            img_msg.step = rgb.shape[1] * 3
            img_msg.data = rgb.tobytes()
            self.hud_pub.publish(img_msg)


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
