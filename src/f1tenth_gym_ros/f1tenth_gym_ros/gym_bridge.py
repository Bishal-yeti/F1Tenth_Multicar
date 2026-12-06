# MIT License
# Copyright (c) 2020 Hongrui Zheng
# (see LICENSE) -- generalized to 1..4 agents for the Final Project (static + dynamic-overtaking challenges)
#
# Agent 0 = ego ("ego_racecar"), agent 1 = "opp_racecar", agent 2 = "opp_racecar2", agent 3 = "opp_racecar3".
# Topic naming (backwards compatible with the 1 / 2 agent versions):
#   ego : /scan, /drive,  /ego_racecar/odom
#   opp1: /opp_scan,  /opp_drive,  /opp_racecar/odom
#   oppK: /opp_scanK, /opp_driveK, /opp_racecarK/odom      (K = 2, 3)

import os
import warnings
warnings.filterwarnings('ignore', message='Chosen integrator is RK4')
import numpy as np
import gym
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TransformStamped, Transform
from ackermann_msgs.msg import AckermannDriveStamped
from builtin_interfaces.msg import Time
from tf2_ros import TransformBroadcaster
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        for name, default in [
            ('ego_namespace', ''), ('ego_odom_topic', ''), ('ego_opp_odom_topic', ''),
            ('ego_scan_topic', ''), ('ego_drive_topic', ''),
            ('opp_namespace', ''), ('opp_odom_topic', ''), ('opp_ego_odom_topic', ''),
            ('opp_scan_topic', ''), ('opp_drive_topic', ''),
            ('scan_distance_to_base_link', 0.0), ('scan_fov', 0.0), ('scan_beams', 0),
            ('map_path', ''), ('map_img_ext', ''), ('num_agent', 0),
            ('sx', 0.0), ('sy', 0.0), ('stheta', 0.0),
            ('sx1', 0.0), ('sy1', 0.0), ('stheta1', 0.0),
            ('sx2', 0.0), ('sy2', 0.0), ('stheta2', 0.0),
            ('sx3', 0.0), ('sy3', 0.0), ('stheta3', 0.0),
            ('kb_teleop', False),
        ]:
            self.declare_parameter(name, default)

        n = self.get_parameter('num_agent').value
        if type(n) != int or n < 1 or n > 4:
            raise ValueError('num_agent should be an int in 1..4.')
        self.n = n

        raw_map_path = os.path.expanduser(self.get_parameter('map_path').value)
        if not os.path.exists(raw_map_path + '.yaml'):
            map_name = os.path.basename(raw_map_path.rstrip('/'))
            share_path = os.path.join(get_package_share_directory('f1tenth_gym_ros'), 'maps', map_name)
            if os.path.exists(share_path + '.yaml'):
                raw_map_path = share_path
        self.env = gym.make('f110_gym:f110-v0', map=raw_map_path,
                            map_ext=self.get_parameter('map_img_ext').value, num_agents=n)

        # ---- per-agent state / names ----
        g = self.get_parameter
        ego_ns = g('ego_namespace').value
        opp_ns = g('opp_namespace').value
        self.ns = [ego_ns] + [opp_ns if k == 1 else f'{opp_ns}{k}' for k in range(1, n)]
        sfx = lambda k: '' if k == 1 else str(k)
        self.scan_topics = [g('ego_scan_topic').value] + [g('opp_scan_topic').value + sfx(k) for k in range(1, n)]
        self.drive_topics = [g('ego_drive_topic').value] + [g('opp_drive_topic').value + sfx(k) for k in range(1, n)]
        self.odom_topics = [ego_ns + '/' + g('ego_odom_topic').value] + \
                           [self.ns[k] + '/' + g('opp_odom_topic').value for k in range(1, n)]

        keys = [('sx', 'sy', 'stheta'), ('sx1', 'sy1', 'stheta1'), ('sx2', 'sy2', 'stheta2'), ('sx3', 'sy3', 'stheta3')]
        self.pose = [[g(a).value, g(b).value, g(c).value] for (a, b, c) in keys[:n]]
        self.speed = [[0.0, 0.0, 0.0] for _ in range(n)]
        self.req_speed = [0.0] * n
        self.steer = [0.0] * n
        self.drive_published = [False] * n
        self.got_cmd = [False] * n
        self.wait_ticks = 0
        self.sim_steps = 0
        self.t0_ns = None
        self._idle_ticks = 0
        self._start_wait_ticks = 0
        self._ready_settle_ticks = 0
        self.max_wait_ticks = 60 if n > 1 else 5
        self.ego_pose = self.pose[0]  # alias kept for compatibility

        fov = g('scan_fov').value
        self.angle_min = -fov / 2.
        self.angle_max = fov / 2.
        self.angle_inc = fov / g('scan_beams').value
        self.scan_distance_to_base_link = g('scan_distance_to_base_link').value

        self.obs, _, self.done, _ = self.env.reset(np.array(self.pose))
        self.scans = [list(self.obs['scans'][i]) for i in range(n)]

        self.br = TransformBroadcaster(self)
        self.scan_pubs = [self.create_publisher(LaserScan, self.scan_topics[i], 10) for i in range(n)]
        self.odom_pubs = [self.create_publisher(Odometry, self.odom_topics[i], 10) for i in range(n)]
        if n >= 2:  # legacy cross-odometry topics between ego and opponent 1
            self.ego_opp_odom_pub = self.create_publisher(
                Odometry, ego_ns + '/' + g('ego_opp_odom_topic').value, 10)
            self.opp_ego_odom_pub = self.create_publisher(
                Odometry, self.ns[1] + '/' + g('opp_ego_odom_topic').value, 10)

        self.drive_subs = []
        for i in range(n):
            qos = 1
            self.drive_subs.append(self.create_subscription(
                AckermannDriveStamped, self.drive_topics[i],
                (lambda msg, idx=i: self.drive_callback(msg, idx)), qos))
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.ego_reset_callback, 10)
        if n >= 2:
            self.create_subscription(PoseStamped, '/goal_pose', self.opp_reset_callback, 10)
        if g('kb_teleop').value:
            self.create_subscription(Twist, '/cmd_vel', self.teleop_callback, 10)

        # 100 Hz lockstep physics (5 ms polling when n > 1; scan/odom/TF share aligned sim timestamps)
        timer_period = 0.005 if n > 1 else 0.01
        self.drive_timer = self.create_timer(timer_period, self.drive_timer_callback)

    # ------------------------------------------------------------------ callbacks
    def drive_callback(self, msg, idx):
        self.req_speed[idx] = msg.drive.speed
        self.steer[idx] = msg.drive.steering_angle
        self.drive_published[idx] = True
        self.got_cmd[idx] = True

    def _reset_agent(self, idx, x, y, th):
        poses = [[float(self.obs['poses_x'][i]), float(self.obs['poses_y'][i]), float(self.obs['poses_theta'][i])]
                 for i in range(self.n)]
        poses[idx] = [x, y, th]
        self.obs, _, self.done, _ = self.env.reset(np.array(poses))

    def ego_reset_callback(self, m):
        q = m.pose.pose.orientation
        _, _, th = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        self._reset_agent(0, m.pose.pose.position.x, m.pose.pose.position.y, th)

    def opp_reset_callback(self, m):
        q = m.pose.orientation
        _, _, th = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        self._reset_agent(1, m.pose.position.x, m.pose.position.y, th)

    def teleop_callback(self, twist_msg):
        self.drive_published[0] = True
        self.req_speed[0] = twist_msg.linear.x
        self.steer[0] = 0.3 if twist_msg.angular.z > 0.0 else (-0.3 if twist_msg.angular.z < 0.0 else 0.0)

    def drive_timer_callback(self):
        if not all(self.drive_published):
            self._idle_ticks += 1
            if self.n == 1:
                self._update_sim_state()
                self.timer_callback()
                return
            # Wait until all N controllers are both publishing drive and subscribed to odom+scan,
            # plus a 200 ms DDS endpoint-matching settle delay, so every controller starts on tick 0.
            all_ready = (
                all(self.count_publishers(t) > 0 for t in self.drive_topics) and
                all(p.get_subscription_count() > 0 for p in self.scan_pubs) and
                all(p.get_subscription_count() > 0 for p in self.odom_pubs)
            )
            if all_ready:
                self._ready_settle_ticks += 1
                if self._ready_settle_ticks >= 40:
                    if self._start_wait_ticks % 200 == 0:
                        self._update_sim_state()
                        self.timer_callback()
                    self._start_wait_ticks += 1
            else:
                self._ready_settle_ticks = 0
                if self._idle_ticks % 10 == 0:
                    # Keep TF alive for RViz2 while waiting for controllers to connect
                    ts = self.get_clock().now().to_msg()
                    self._update_sim_state()
                    for i in range(self.n):
                        self._publish_agent_tf(i, ts)
            return
        all_alive = all(self.count_publishers(t) > 0 for t in self.drive_topics)
        effective_max_wait = 1000 if (self.n > 1 and all_alive) else self.max_wait_ticks
        if all(self.got_cmd) or self.wait_ticks >= effective_max_wait:
            if self.t0_ns is None:
                self.t0_ns = self.get_clock().now().nanoseconds
            act = np.array([[self.steer[i], self.req_speed[i]] for i in range(self.n)])
            self.obs, _, self.done, _ = self.env.step(act)
            self.sim_steps += 1
            self.got_cmd = [False] * self.n
            self.wait_ticks = 0
            self._update_sim_state()
            self.timer_callback()
        else:
            self.wait_ticks += 1

    def _update_sim_state(self):
        for i in range(self.n):
            self.scans[i] = list(self.obs['scans'][i])
            self.pose[i][0] = self.obs['poses_x'][i]
            self.pose[i][1] = self.obs['poses_y'][i]
            self.pose[i][2] = self.obs['poses_theta'][i]
            self.speed[i][0] = self.obs['linear_vels_x'][i]
            self.speed[i][1] = self.obs['linear_vels_y'][i]
            self.speed[i][2] = self.obs['ang_vels_z'][i]

    # ------------------------------------------------------------------ publishing
    def timer_callback(self):
        if self.t0_ns is None:
            ts = self.get_clock().now().to_msg()
        else:
            ns = self.t0_ns + self.sim_steps * 10_000_000
            ts = Time(sec=int(ns // 1_000_000_000), nanosec=int(ns % 1_000_000_000))
        odoms = []
        for i in range(self.n):
            odoms.append(self._odom_msg(i, ts))
            self.odom_pubs[i].publish(odoms[i])
        if self.n >= 2:
            self.opp_ego_odom_pub.publish(odoms[0])
            self.ego_opp_odom_pub.publish(odoms[1])
        for i in range(self.n):
            scan = LaserScan()
            scan.header.stamp = ts
            scan.header.frame_id = self.ns[i] + '/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.
            scan.range_max = 30.
            scan.ranges = self.scans[i]
            self.scan_pubs[i].publish(scan)
        for i in range(self.n):
            self._publish_agent_tf(i, ts)

    def _odom_msg(self, i, ts):
        o = Odometry()
        o.header.stamp = ts
        o.header.frame_id = 'map'
        o.child_frame_id = self.ns[i] + '/base_link'
        o.pose.pose.position.x = self.pose[i][0]
        o.pose.pose.position.y = self.pose[i][1]
        q = euler.euler2quat(0., 0., self.pose[i][2], axes='sxyz')
        o.pose.pose.orientation.x, o.pose.pose.orientation.y = q[1], q[2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = q[3], q[0]
        o.twist.twist.linear.x = self.speed[i][0]
        o.twist.twist.linear.y = self.speed[i][1]
        o.twist.twist.angular.z = self.speed[i][2]
        return o

    def _tf(self, ts, parent, child, x=0., y=0., q=(1., 0., 0., 0.)):
        t = TransformStamped()
        t.header.stamp = ts
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.w, t.transform.rotation.x = q[0], q[1]
        t.transform.rotation.y, t.transform.rotation.z = q[2], q[3]
        self.br.sendTransform(t)

    def _publish_agent_tf(self, i, ts):
        ns = self.ns[i]
        q = euler.euler2quat(0., 0., self.pose[i][2], axes='sxyz')
        self._tf(ts, 'map', ns + '/base_link', self.pose[i][0], self.pose[i][1], q)
        self._tf(ts, ns + '/base_link', ns + '/laser', self.scan_distance_to_base_link)
        wq = euler.euler2quat(0., 0., self.steer[i], axes='sxyz')
        for side in ('left', 'right'):
            self._tf(ts, f'{ns}/front_{side}_hinge', f'{ns}/front_{side}_wheel', 0., 0., wq)


def main(args=None):
    rclpy.init(args=args)
    node = GymBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as exc:
        if 'ExternalShutdownException' not in type(exc).__name__:
            raise
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except (KeyboardInterrupt, Exception):
            pass


if __name__ == '__main__':
    main()
