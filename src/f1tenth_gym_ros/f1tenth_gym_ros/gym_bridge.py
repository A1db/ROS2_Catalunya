# MIT License

# Copyright (c) 2020 Hongrui Zheng

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

import time
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TransformStamped, Transform
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster

import gym
import f110_gym  # noqa: F401 - registers 'f110-v0'
import numpy as np
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        self.declare_parameter('ego_namespace', 'ego_racecar')
        self.declare_parameter('ego_odom_topic', 'odom')
        self.declare_parameter('ego_opp_odom_topic', 'opp_odom')
        self.declare_parameter('ego_scan_topic', 'scan')
        self.declare_parameter('ego_drive_topic', 'drive')

        self.declare_parameter('opp_namespace', 'opp_racecar')
        self.declare_parameter('opp_odom_topic', 'odom')
        self.declare_parameter('opp_ego_odom_topic', 'opp_odom')
        self.declare_parameter('opp_scan_topic', 'opp_scan')
        self.declare_parameter('opp_drive_topic', 'opp_drive')

        self.declare_parameter('scan_distance_to_base_link', 0.0)
        self.declare_parameter('scan_fov', 4.7)
        self.declare_parameter('scan_beams', 1080)
        self.declare_parameter('scan_range_max', 12.0)

        self.declare_parameter('map_path', '')
        self.declare_parameter('map_img_ext', '.png')

        self.declare_parameter('num_agent', 1)

        self.declare_parameter('sx', 0.0)
        self.declare_parameter('sy', 0.0)
        self.declare_parameter('stheta', 0.0)

        self.declare_parameter('kb_teleop', False)
        self.declare_parameter('command_timeout', 0.5)

        num_agents = self.get_parameter('num_agent').value
        if type(num_agents) != int or num_agents < 1:
            raise ValueError('num_agent must be a positive integer.')
        self.num_agents = num_agents
        self.has_opp = num_agents >= 2

        # Declare opponent start poses sx1..sx{N-1}, sy1..sy{N-1}, stheta1..stheta{N-1}
        for i in range(1, num_agents):
            self.declare_parameter(f'sx{i}', 0.0)
            self.declare_parameter(f'sy{i}', 0.0)
            self.declare_parameter(f'stheta{i}', 0.0)

        # Create Gym environment (unwrapped avoids gym>=0.23 OrderEnforcing.reset() wrapper)
        env_kwargs = dict(
            map=self.get_parameter('map_path').value,
            map_ext=self.get_parameter('map_img_ext').value,
            num_agents=num_agents,
        )
        try:
            self.env = gym.make('f110_gym:f110-v0', **env_kwargs).unwrapped
        except Exception:
            self.env = gym.make('f110-v0', **env_kwargs).unwrapped

        scan_fov = float(self.get_parameter('scan_fov').value)
        scan_beams = int(self.get_parameter('scan_beams').value)
        if scan_beams < 2:
            raise ValueError('scan_beams must be at least 2.')
        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / (scan_beams - 1)
        self.scan_range_max = float(self.get_parameter('scan_range_max').value)
        if not np.isfinite(self.scan_range_max) or self.scan_range_max <= 0.0:
            raise ValueError('scan_range_max must be a positive finite value.')
        self.scan_distance_to_base_link = float(self.get_parameter('scan_distance_to_base_link').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        if self.command_timeout <= 0.0:
            raise ValueError('command_timeout must be greater than zero.')

        ego_ns = self.get_parameter('ego_namespace').value
        opp_ns = self.get_parameter('opp_namespace').value
        self.ego_namespace = ego_ns
        self.opp_namespace = opp_ns

        # Build per-agent state list; index 0 is ego, indices 1..N-1 are opponents.
        # Keep num_agent == 2 topic names identical to the original bridge.
        self.agents = []
        init_poses = []
        for i in range(num_agents):
            if i == 0:
                pose = [
                    float(self.get_parameter('sx').value),
                    float(self.get_parameter('sy').value),
                    float(self.get_parameter('stheta').value),
                ]
                ns = ego_ns
                scan_topic = self.get_parameter('ego_scan_topic').value
                odom_topic = f"{ego_ns}/{self.get_parameter('ego_odom_topic').value}"
                drive_topic = self.get_parameter('ego_drive_topic').value
                label = 'Ego'
            else:
                pose = [
                    float(self.get_parameter(f'sx{i}').value),
                    float(self.get_parameter(f'sy{i}').value),
                    float(self.get_parameter(f'stheta{i}').value),
                ]
                if num_agents == 2:
                    ns = opp_ns
                    scan_topic = self.get_parameter('opp_scan_topic').value
                    odom_topic = f"{opp_ns}/{self.get_parameter('opp_odom_topic').value}"
                    drive_topic = self.get_parameter('opp_drive_topic').value
                else:
                    ns = f'{opp_ns}_{i}'
                    scan_topic = f'opp_{i}/scan'
                    odom_topic = f'{ns}/odom'
                    drive_topic = f'opp_{i}/drive'
                label = f'Opponent {i}'

            init_poses.append(pose)
            self.agents.append({
                'idx': i,
                'label': label,
                'ns': ns,
                'pose': list(pose),
                'speed': [0.0, 0.0, 0.0],
                'req_speed': 0.0,
                'steer': 0.0,
                'drive_published': False,
                'command_time': None,
                'timeout_logged': False,
                'scan': [],
                'scan_pub': self.create_publisher(LaserScan, scan_topic, 10),
                'odom_pub': self.create_publisher(Odometry, odom_topic, 10),
                'drive_sub': self.create_subscription(
                    AckermannDriveStamped,
                    drive_topic,
                    lambda msg, agent_idx=i: self._drive_callback(agent_idx, msg),
                    10,
                ),
            })

        # Cross-odom publishers preserved for 2-agent compatibility
        if num_agents == 2:
            ego_opp_odom_topic = f"{ego_ns}/{self.get_parameter('ego_opp_odom_topic').value}"
            opp_ego_odom_topic = f"{opp_ns}/{self.get_parameter('opp_ego_odom_topic').value}"
            self.ego_opp_odom_pub = self.create_publisher(Odometry, ego_opp_odom_topic, 10)
            self.opp_ego_odom_pub = self.create_publisher(Odometry, opp_ego_odom_topic, 10)
        else:
            self.ego_opp_odom_pub = None
            self.opp_ego_odom_pub = None

        self.obs, _, self.done, _ = self.env.reset(np.array(init_poses))
        self._update_sim_state()

        self.br = TransformBroadcaster(self)
        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.timer = self.create_timer(0.004, self.timer_callback)

        self.ego_reset_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.ego_reset_callback, 10)
        if self.has_opp:
            self.opp_reset_sub = self.create_subscription(
                PoseStamped, '/goal_pose', self.opp_reset_callback, 10)

        if self.get_parameter('kb_teleop').value:
            self.teleop_sub = self.create_subscription(
                Twist, '/cmd_vel', self.teleop_callback, 10)

    def _drive_callback(self, idx, drive_msg):
        ag = self.agents[idx]
        ag['req_speed'] = drive_msg.drive.speed
        ag['steer'] = drive_msg.drive.steering_angle
        ag['drive_published'] = True
        ag['command_time'] = time.monotonic()
        ag['timeout_logged'] = False

    def ego_reset_callback(self, pose_msg):
        rx = pose_msg.pose.pose.position.x
        ry = pose_msg.pose.pose.position.y
        q = pose_msg.pose.pose.orientation
        _, _, rtheta = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        poses = [[rx, ry, rtheta]]
        for i in range(1, self.num_agents):
            poses.append([
                float(self.obs['poses_x'][i]),
                float(self.obs['poses_y'][i]),
                float(self.obs['poses_theta'][i]),
            ])
        self.obs, _, self.done, _ = self.env.reset(np.array(poses))
        self._update_sim_state()

    def opp_reset_callback(self, pose_msg):
        if not self.has_opp:
            return
        rx = pose_msg.pose.position.x
        ry = pose_msg.pose.position.y
        q = pose_msg.pose.orientation
        _, _, rtheta = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        poses = [list(self.agents[0]['pose']), [rx, ry, rtheta]]
        for i in range(2, self.num_agents):
            poses.append(list(self.agents[i]['pose']))
        self.obs, _, self.done, _ = self.env.reset(np.array(poses))
        self._update_sim_state()

    def teleop_callback(self, twist_msg):
        ego = self.agents[0]
        ego['drive_published'] = True
        ego['req_speed'] = twist_msg.linear.x
        if twist_msg.angular.z > 0.0:
            ego['steer'] = 0.3
        elif twist_msg.angular.z < 0.0:
            ego['steer'] = -0.3
        else:
            ego['steer'] = 0.0
        ego['command_time'] = time.monotonic()
        ego['timeout_logged'] = False

    def drive_timer_callback(self):
        now = time.monotonic()
        any_published = False
        actions = []

        for ag in self.agents:
            active = (ag['command_time'] is not None and
                      now - ag['command_time'] <= self.command_timeout)
            if ag['drive_published'] and not active:
                ag['req_speed'], ag['steer'] = 0.0, 0.0
                if not ag['timeout_logged']:
                    self.get_logger().warn(f"{ag['label']} drive command timed out; commanding a stop.")
                    ag['timeout_logged'] = True
            if ag['drive_published']:
                any_published = True
            actions.append([ag['steer'], ag['req_speed']] if active else [0.0, 0.0])

        if any_published:
            self.obs, _, self.done, _ = self.env.step(np.array(actions))
        self._update_sim_state()

    def timer_callback(self):
        ts = self.get_clock().now().to_msg()
        odom_msgs = []
        for ag in self.agents:
            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = f"{ag['ns']}/laser"
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.0
            scan.range_max = self.scan_range_max
            scan.ranges = np.clip(
                np.nan_to_num(
                    np.asarray(ag['scan']),
                    nan=self.scan_range_max,
                    posinf=self.scan_range_max,
                    neginf=0.0,
                ),
                0.0,
                self.scan_range_max,
            ).tolist()
            ag['scan_pub'].publish(scan)

            odom = self._build_odom(ag, ts)
            ag['odom_pub'].publish(odom)
            odom_msgs.append(odom)

            self._publish_agent_transforms(ag, ts)

        if self.num_agents == 2 and self.ego_opp_odom_pub is not None:
            self.opp_ego_odom_pub.publish(odom_msgs[0])
            self.ego_opp_odom_pub.publish(odom_msgs[1])

    def _update_sim_state(self):
        for i, ag in enumerate(self.agents):
            ag['scan'] = list(self.obs['scans'][i])
            ag['pose'][0] = float(self.obs['poses_x'][i])
            ag['pose'][1] = float(self.obs['poses_y'][i])
            ag['pose'][2] = float(self.obs['poses_theta'][i])
            ag['speed'][0] = float(self.obs['linear_vels_x'][i])
            ag['speed'][1] = float(self.obs['linear_vels_y'][i])
            ag['speed'][2] = float(self.obs['ang_vels_z'][i])

    def _build_odom(self, ag, ts):
        odom = Odometry()
        odom.header.stamp = ts
        odom.header.frame_id = 'map'
        odom.child_frame_id = f"{ag['ns']}/base_link"
        odom.pose.pose.position.x = ag['pose'][0]
        odom.pose.pose.position.y = ag['pose'][1]
        quat = euler.euler2quat(0.0, 0.0, ag['pose'][2], axes='sxyz')
        odom.pose.pose.orientation.x = quat[1]
        odom.pose.pose.orientation.y = quat[2]
        odom.pose.pose.orientation.z = quat[3]
        odom.pose.pose.orientation.w = quat[0]
        odom.twist.twist.linear.x = ag['speed'][0]
        odom.twist.twist.linear.y = ag['speed'][1]
        odom.twist.twist.angular.z = ag['speed'][2]
        return odom

    def _publish_agent_transforms(self, ag, ts):
        ns = ag['ns']
        # map -> <ns>/base_link
        t = Transform()
        t.translation.x = ag['pose'][0]
        t.translation.y = ag['pose'][1]
        t.translation.z = 0.0
        quat = euler.euler2quat(0.0, 0.0, ag['pose'][2], axes='sxyz')
        t.rotation.x = quat[1]
        t.rotation.y = quat[2]
        t.rotation.z = quat[3]
        t.rotation.w = quat[0]

        base_ts = TransformStamped()
        base_ts.transform = t
        base_ts.header.stamp = ts
        base_ts.header.frame_id = 'map'
        base_ts.child_frame_id = f'{ns}/base_link'
        self.br.sendTransform(base_ts)

        # <ns>/base_link -> <ns>/laser
        scan_ts = TransformStamped()
        scan_ts.transform.translation.x = self.scan_distance_to_base_link
        scan_ts.transform.rotation.w = 1.0
        scan_ts.header.stamp = ts
        scan_ts.header.frame_id = f'{ns}/base_link'
        scan_ts.child_frame_id = f'{ns}/laser'
        self.br.sendTransform(scan_ts)

        # Front wheel steering hinges
        wheel_ts = TransformStamped()
        wquat = euler.euler2quat(0.0, 0.0, ag['steer'], axes='sxyz')
        wheel_ts.transform.rotation.x = wquat[1]
        wheel_ts.transform.rotation.y = wquat[2]
        wheel_ts.transform.rotation.z = wquat[3]
        wheel_ts.transform.rotation.w = wquat[0]
        wheel_ts.header.stamp = ts
        for side in ('left', 'right'):
            wheel_ts.header.frame_id = f'{ns}/front_{side}_hinge'
            wheel_ts.child_frame_id = f'{ns}/front_{side}_wheel'
            self.br.sendTransform(wheel_ts)


def main(args=None):
    rclpy.init(args=args)
    gym_bridge = GymBridge()
    try:
        rclpy.spin(gym_bridge)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            gym_bridge.env.close()
        except KeyboardInterrupt:
            pass
        try:
            gym_bridge.destroy_node()
        except (KeyboardInterrupt, RuntimeError):
            pass
        try:
            rclpy.try_shutdown()
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
