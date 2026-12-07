#!/usr/bin/env python3
"""
Dedicated ROS 2 Main-Car Overtaking Controller Node (`main_overtake_node`).

Runs MainOvertakeCore on the main (ego) F1Tenth car with integrated:
  - Automatic Lap Counter (/lap_count)
  - Lap Timer & Fastest Lap (/lap_time, /best_lap_time, /race_telemetry)
  - Live Graphical Telemetry Dashboard Window (RaceTelemetryGUI)
  - RViz2 3D HUD & Trajectory Markers (/lap_hud_markers, /ftg_hud_marker, /ftg_target_marker, /ftg_path)
  - CSV lap-by-lap logging and Active Steered Cooldown Braking after target_laps (10) laps
"""

import csv
import os
import sys
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Point
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Int32, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from controllers.main_overtake_core import MainOvertakeCore, MAIN_OVERTAKE_DEFAULTS
from controllers.telemetry_gui import RaceTelemetryGUI


class MainOvertakeNode(Node):
    def __init__(self):
        super().__init__('main_overtake_node')

        for key, default_val in MAIN_OVERTAKE_DEFAULTS.items():
            self.declare_parameter(key, default_val)

        self.declare_parameter('target_laps', 10)
        self.declare_parameter('stop_after_target_laps', True)
        self.declare_parameter('enable_gui', True)
        self.declare_parameter('quiet', False)
        self.declare_parameter('csv_log_path', 'data/final_project/ros_main_overtake_laps.csv')
        self.declare_parameter('gains_csv_path', 'data/final_project/ros_main_overtake_gains.csv')

        core_params = {}
        for key, default_val in MAIN_OVERTAKE_DEFAULTS.items():
            val = self.get_parameter(key).value
            if isinstance(default_val, bool):
                core_params[key] = bool(val)
            elif isinstance(default_val, int):
                core_params[key] = int(val)
            elif isinstance(default_val, float):
                core_params[key] = float(val)
            else:
                core_params[key] = str(val)

        self.core = MainOvertakeCore(**core_params)
        self.target_laps = int(self.get_parameter('target_laps').value)
        self.stop_after_target_laps = bool(self.get_parameter('stop_after_target_laps').value)
        self.enable_gui = bool(self.get_parameter('enable_gui').value)
        self.quiet = bool(self.get_parameter('quiet').value)
        self.csv_log_path = str(self.get_parameter('csv_log_path').value)
        self.gains_csv_path = str(self.get_parameter('gains_csv_path').value)

        self.prev_steer = 0.0
        self.current_vel = 0.0
        self.current_speed_cmd = 0.0

        self.start_pose = None
        self.prev_s_along_start = None
        self.current_pose = (0.0, 0.0)
        self.current_yaw = 0.0
        self.prev_pose = None
        self.current_lap = 0
        self.race_start_time = None
        self.lap_start_time = None
        self.lap_times = []
        self.lap_distances = []
        self.lap_max_speeds = []
        self.lap_min_clearances = []
        self.lap_gains_vs_lap1 = []
        self.lap_gains_vs_prev = []
        self.best_lap_time = float('inf')
        self.left_start_zone = False
        self.distance_traveled_this_lap = 0.0
        self.total_distance = 0.0
        self.race_finished = False
        self.stop_packets_sent = 0

        self.min_wall_clearance_this_lap = float('inf')
        self.peak_velocity_this_lap = 0.0
        self.total_collisions = 0
        self.last_timer_print_sim_time = 0.0
        self.last_console_print_sim_time = -10.0
        self.last_hud_pub_sim_time = 0.0
        self.trajectory_points = []
        self.last_traj_pose = None
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'

        self.gui = (
            RaceTelemetryGUI(
                title='F1Tenth Sakhir GP — Main Overtake Controller',
                target_laps=self.target_laps,
            )
            if self.enable_gui else None
        )

        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.lap_count_pub = self.create_publisher(Int32, '/lap_count', 10)
        self.lap_time_pub = self.create_publisher(Float32, '/lap_time', 10)
        self.best_lap_pub = self.create_publisher(Float32, '/best_lap_time', 10)
        self.telemetry_pub = self.create_publisher(String, '/race_telemetry', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/lap_hud_markers', 10)
        self.hud_marker_pub = self.create_publisher(Marker, '/ftg_hud_marker', 10)
        self.target_marker_pub = self.create_publisher(Marker, '/ftg_target_marker', 10)
        self.traj_marker_pub = self.create_publisher(Marker, '/ftg_trajectory_marker', 10)
        self.path_pub = self.create_publisher(Path, '/ftg_path', 10)

        self.odom_sub = self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 1)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.lidar_callback, 1)

        self.received_first_scan = False
        self.connection_check_timer = None if self.quiet else self.create_timer(15.0, self._check_simulator_connection)
        if not self.quiet:
            self.get_logger().info(
                f"[MAIN OVERTAKE] Ready | speed={self.core.p['max_speed']:.1f}/{self.core.p['min_speed']:.1f} m/s, "
                f"bubble={self.core.p['bubble_radius']:.2f}m, guard={self.core.side_guard_dist:.2f}m, target={self.target_laps} laps"
            )

    def _check_simulator_connection(self):
        if not self.received_first_scan:
            self.get_logger().warn('Waiting for /scan from simulator...')
        elif self.connection_check_timer is not None:
            self.connection_check_timer.cancel()

    def _sim_time(self, stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def odom_callback(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.current_pose = (x, y)

        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.current_vel = float(np.hypot(vx, vy))
        self.peak_velocity_this_lap = max(self.peak_velocity_this_lap, self.current_vel)

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = float(np.arctan2(siny_cosp, cosy_cosp))
        self.current_yaw = yaw

        t_sim = self._sim_time(msg.header.stamp)
        if self.start_pose is None:
            self.start_pose = (x, y, yaw)
            self.prev_s_along_start = 0.0
            self.race_start_time = t_sim
            self.lap_start_time = t_sim
            self.prev_pose = (x, y)
            if not self.quiet:
                self.get_logger().info(
                    f'[START] Armed at x={x:.2f}m, y={y:.2f}m, yaw={np.rad2deg(yaw):.1f} deg'
                )
            return

        if self.prev_pose is not None:
            step_dist = float(np.hypot(x - self.prev_pose[0], y - self.prev_pose[1]))
            if step_dist > 5.0:
                self.get_logger().warn(f'Simulator reset detected ({step_dist:.2f}m). Resetting lap timer.')
                self.start_pose = (x, y, yaw)
                self.prev_s_along_start = 0.0
                self.current_lap = 0
                self.race_start_time = t_sim
                self.lap_start_time = t_sim
                self.left_start_zone = False
                self.distance_traveled_this_lap = 0.0
                self.prev_pose = (x, y)
                return
            self.distance_traveled_this_lap += step_dist
            self.total_distance += step_dist
        self.prev_pose = (x, y)

        if self.last_traj_pose is None or float(np.hypot(x - self.last_traj_pose[0], y - self.last_traj_pose[1])) >= 1.50:
            self.last_traj_pose = (x, y)
            self.trajectory_points.append(Point(x=float(x), y=float(y), z=0.05))
            if len(self.trajectory_points) > 300:
                self.trajectory_points = self.trajectory_points[-300:]

        self._check_start_finish_crossing(t_sim)
        self._publish_live_timer_ticker(t_sim)
        self._publish_hud_markers(msg.header.stamp)

    def _check_start_finish_crossing(self, t_sim):
        if self.race_finished or self.start_pose is None:
            return

        x0, y0, yaw0 = self.start_pose
        x, y = self.current_pose
        dx, dy = x - x0, y - y0
        dist_to_start = float(np.hypot(dx, dy))
        fx, fy = float(np.cos(yaw0)), float(np.sin(yaw0))
        s_along = dx * fx + dy * fy
        lat_offset = abs(-dx * fy + dy * fx)
        crossed_line = (self.prev_s_along_start is not None and self.prev_s_along_start < 0.0 <= s_along)
        self.prev_s_along_start = s_along

        if dist_to_start > 8.0 and self.distance_traveled_this_lap > 150.0:
            self.left_start_zone = True

        gate_radius = 6.0
        min_lap_duration = 20.0
        min_lap_distance = 280.0
        elapsed_lap = t_sim - (self.lap_start_time or t_sim)
        yaw_diff = abs(np.arctan2(np.sin(self.current_yaw - yaw0), np.cos(self.current_yaw - yaw0)))

        if (self.left_start_zone and crossed_line and lat_offset < gate_radius and
                elapsed_lap > min_lap_duration and self.distance_traveled_this_lap > min_lap_distance and
                yaw_diff < 1.3):
            self.current_lap += 1
            lap_time = elapsed_lap
            gain_vs_lap1 = (self.lap_times[0] - lap_time) if self.lap_times else 0.0
            gain_vs_prev = (self.lap_times[-1] - lap_time) if self.lap_times else 0.0

            self.lap_times.append(lap_time)
            self.lap_distances.append(self.distance_traveled_this_lap)
            self.lap_max_speeds.append(self.peak_velocity_this_lap)
            self.lap_min_clearances.append(self.min_wall_clearance_this_lap)
            self.lap_gains_vs_lap1.append(gain_vs_lap1)
            self.lap_gains_vs_prev.append(gain_vs_prev)

            if lap_time < self.best_lap_time:
                self.best_lap_time = lap_time

            self._log_completed_lap(t_sim, lap_time, gain_vs_lap1, gain_vs_prev)

            self.left_start_zone = False
            self.lap_start_time = t_sim
            self.distance_traveled_this_lap = 0.0
            self.min_wall_clearance_this_lap = float('inf')
            self.peak_velocity_this_lap = self.current_vel

            self.lap_count_pub.publish(Int32(data=self.current_lap))
            self.lap_time_pub.publish(Float32(data=float(lap_time)))
            self.best_lap_pub.publish(Float32(data=float(self.best_lap_time)))

            if self.stop_after_target_laps and self.current_lap >= self.target_laps:
                self._finish_race_and_stop()

    def _log_completed_lap(self, t_sim, lap_time, gain_vs_lap1, gain_vs_prev):
        avg_lap = float(np.mean(self.lap_times))
        total_time = t_sim - self.race_start_time
        cum_saved = float(np.sum([max(0.0, g) for g in self.lap_gains_vs_lap1]))

        if not self.quiet:
            self.get_logger().info(
                f"[LAP {self.current_lap:2d}/{self.target_laps:2d}] Time: {lap_time:6.3f}s | Best: {self.best_lap_time:6.3f}s | "
                f"Avg: {avg_lap:6.3f}s | Dist: {self.distance_traveled_this_lap:5.1f}m | "
                f"Peak: {self.peak_velocity_this_lap:5.2f}m/s | Clear: {self.min_wall_clearance_this_lap:5.3f}m | Col: {self.total_collisions}"
            )

        if self.gui is not None:
            self.gui.add_completed_lap(
                lap_num=self.current_lap,
                trim='OVT',
                lap_time=lap_time,
                gain_vs_lap1=gain_vs_lap1,
                gain_vs_prev=gain_vs_prev,
                lap_dist=self.distance_traveled_this_lap,
                peak_speed=self.peak_velocity_this_lap,
                min_clear=self.min_wall_clearance_this_lap,
            )
        self._append_lap_to_csv(lap_time, gain_vs_lap1, gain_vs_prev, cum_saved, avg_lap, total_time)

    def _append_lap_to_csv(self, lap_time, gain_vs_lap1, gain_vs_prev, cum_saved, avg_lap, total_time):
        mode = 'w' if self.current_lap == 1 else 'a'
        try:
            os.makedirs(os.path.dirname(self.csv_log_path) or '.', exist_ok=True)
            with open(self.csv_log_path, mode, newline='') as f:
                writer = csv.writer(f)
                if mode == 'w':
                    writer.writerow([
                        'lap_number', 'pace_trim', 'lap_time_sec', 'time_gained_vs_lap1_sec',
                        'delta_vs_prev_lap_sec', 'cumulative_time_saved_sec', 'best_lap_sec',
                        'avg_lap_sec', 'lap_distance_m', 'max_speed_mps',
                        'min_wall_clearance_m', 'total_elapsed_sec'
                    ])
                writer.writerow([
                    self.current_lap, 'OVT', f'{lap_time:.3f}', f'{gain_vs_lap1:+.3f}',
                    f'{gain_vs_prev:+.3f}', f'{cum_saved:+.3f}', f'{self.best_lap_time:.3f}',
                    f'{avg_lap:.3f}', f'{self.distance_traveled_this_lap:.2f}',
                    f'{self.peak_velocity_this_lap:.2f}', f'{self.min_wall_clearance_this_lap:.3f}',
                    f'{total_time:.3f}'
                ])

            os.makedirs(os.path.dirname(self.gains_csv_path) or '.', exist_ok=True)
            with open(self.gains_csv_path, mode, newline='') as fg:
                gw = csv.writer(fg)
                if mode == 'w':
                    gw.writerow([
                        'lap_number', 'pace_trim', 'lap_time_sec', 'time_gained_vs_lap1_sec',
                        'delta_vs_prev_lap_sec', 'cumulative_time_saved_sec',
                        'trim_min_speed_mps', 'trim_max_speed_mps', 'trim_a_lat_max', 'min_wall_clearance_m'
                    ])
                gw.writerow([
                    self.current_lap, 'OVT', f'{lap_time:.3f}', f'{gain_vs_lap1:+.3f}',
                    f'{gain_vs_prev:+.3f}', f'{cum_saved:+.3f}',
                    f"{self.core.p['min_speed']:.2f}", f"{self.core.p['max_speed']:.2f}",
                    f"{self.core.p['a_lat_max']:.2f}", f'{self.min_wall_clearance_this_lap:.3f}'
                ])
        except Exception as e:
            self.get_logger().error(f'Failed to write CSV log: {e}')

    def _publish_live_timer_ticker(self, t_sim):
        if self.race_finished or (t_sim - self.last_timer_print_sim_time) < 2.0:
            return
        self.last_timer_print_sim_time = t_sim
        elapsed = t_sim - (self.lap_start_time or t_sim)
        last_lap_str = f'{self.lap_times[-1]:.2f}s' if self.lap_times else '--.--s'
        best_lap_str = f'{self.best_lap_time:.2f}s' if self.lap_times else '--.--s'
        last_gain_str = f'{self.lap_gains_vs_lap1[-1]:+.2f}s' if self.lap_gains_vs_lap1 else '+0.00s'

        if (not self.quiet) and (t_sim - self.last_console_print_sim_time) >= 10.0:
            self.last_console_print_sim_time = t_sim
            self.get_logger().info(
                f'[LIVE] Lap {self.current_lap + 1:2d}/{self.target_laps:2d} | Elapsed: {elapsed:5.1f}s | '
                f'Speed: {self.current_vel:4.1f} m/s | Best: {best_lap_str}'
            )
        stat_msg = (
            f'LAP={self.current_lap}/{self.target_laps};TRIM=OVT;'
            f'TIME={elapsed:.2f};BEST={best_lap_str};LAST={last_lap_str};'
            f'GAIN={last_gain_str};SPD={self.current_vel:.2f}'
        )
        self.telemetry_pub.publish(String(data=stat_msg))

    def _finish_race_and_stop(self, reason=None):
        self.race_finished = True
        stop_cmd = AckermannDriveStamped()
        stop_cmd.drive.speed = 0.0
        stop_cmd.drive.steering_angle = float(self.prev_steer) if not reason else 0.0
        self.drive_pub.publish(stop_cmd)

        avg_lap = float(np.mean(self.lap_times)) if self.lap_times else 0.0
        total_time = float(np.sum(self.lap_times)) if self.lap_times else 0.0
        best_lap_str = f'{self.best_lap_time:.3f} s' if self.lap_times else 'N/A'
        title = 'COMPETITION COMPLETE: 10 CONSECUTIVE LAPS' if not reason else f'SESSION CONCLUDED: {reason}'
        if not self.quiet:
            rows = '\n'.join(
                f'  Lap {i + 1:2d}: {lt:6.3f} s (peak {self.lap_max_speeds[i]:.2f} m/s, min_clear {self.lap_min_clearances[i]:.3f} m)'
                for i, lt in enumerate(self.lap_times)
            )
            self.get_logger().info(
                f'\n==================== {title} ====================\n'
                f'{rows}\n'
                f'Best: {best_lap_str} | Avg: {avg_lap:.3f} s | Total: {total_time:.3f} s | Collisions: {self.total_collisions}\n'
                f'CSV: {os.path.abspath(self.csv_log_path)}\n'
                f'====================================================================='
            )
        if reason is not None:
            stop_cmd.drive.steering_angle = 0.0
            for _ in range(15):
                self.drive_pub.publish(stop_cmd)
            sys.exit(0)

    def lidar_callback(self, scan_msg: LaserScan):
        if self.race_finished:
            stop_msg = AckermannDriveStamped()
            stop_msg.header = scan_msg.header
            stop_msg.header.frame_id = 'base_link'
            if self.current_vel > 0.05 and self.stop_packets_sent < 350:
                steer, _ = self.core.step(scan_msg.ranges, scan_msg.angle_min, scan_msg.angle_increment, self.current_vel)
                stop_msg.drive.steering_angle = float(steer)
                stop_msg.drive.speed = 0.0
                self.drive_pub.publish(stop_msg)
                self.stop_packets_sent += 1
            else:
                stop_msg.drive.steering_angle = 0.0
                stop_msg.drive.speed = 0.0
                for _ in range(15):
                    self.drive_pub.publish(stop_msg)
                if not self.quiet:
                    self.get_logger().info('Main car halted at 0.00 m/s. Exiting main_overtake_node.')
                sys.exit(0)
            return

        if not self.received_first_scan:
            self.received_first_scan = True
            if not self.quiet:
                self.get_logger().info('Connected to simulator! Pure-LiDAR overtaking controller active.')

        valid_ranges = [r for r in scan_msg.ranges if 0.05 < r < 30.0]
        min_range = float(np.min(valid_ranges)) if valid_ranges else 30.0
        self.min_wall_clearance_this_lap = min(self.min_wall_clearance_this_lap, min_range)

        t_sim = self._sim_time(scan_msg.header.stamp)
        elapsed_lap = t_sim - (self.lap_start_time or t_sim) if self.lap_start_time else 0.0

        if min_range < 0.14:
            self.total_collisions += 1
            self.get_logger().error(f'EMERGENCY HALT: Barrier collision (clearance={min_range:.3f}m)!')
            self._finish_race_and_stop(reason='COLLISION_WITH_BARRIER')
            return
        if min_range > 12.0 and self.left_start_zone:
            self.get_logger().error(f'EMERGENCY HALT: Track departure (min_range={min_range:.1f}m)!')
            self._finish_race_and_stop(reason='TRACK_DEPARTURE_VOID')
            return
        if self.left_start_zone and elapsed_lap > 240.0:
            self.get_logger().error(f'EMERGENCY HALT: Lap timeout ({elapsed_lap:.1f}s > 240s)!')
            self._finish_race_and_stop(reason='LAP_TIMEOUT_LOST_OR_STUCK')
            return

        steer, speed = self.core.step(scan_msg.ranges, scan_msg.angle_min, scan_msg.angle_increment, self.current_vel)
        self.prev_steer = steer
        self.current_speed_cmd = speed

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = scan_msg.header.stamp
        drive_msg.header.frame_id = 'ego_racecar/base_link'
        drive_msg.drive.steering_angle = float(steer)
        drive_msg.drive.speed = float(speed)
        self.drive_pub.publish(drive_msg)

    def _publish_hud_markers(self, stamp):
        t_sim = self._sim_time(stamp)
        if (t_sim - self.last_hud_pub_sim_time) < 0.10:
            return
        self.last_hud_pub_sim_time = t_sim

        elapsed = t_sim - (self.lap_start_time or t_sim) if not self.race_finished else 0.0
        cum_saved = float(np.sum([max(0.0, g) for g in self.lap_gains_vs_lap1])) if self.lap_gains_vs_lap1 else 0.0
        status_str = 'COOLDOWN STOP' if (self.race_finished and self.current_vel > 0.05) else (
            'FINISHED (10/10)' if self.race_finished else 'RACING'
        )
        if self.gui is not None:
            self.gui.update_live(
                status=status_str,
                trim='OVT',
                current_lap=self.current_lap,
                current_lap_time=elapsed,
                best_lap_time=self.best_lap_time if self.lap_times else None,
                cum_saved=cum_saved,
                speed_mps=self.current_vel,
                peak_speed_mps=self.peak_velocity_this_lap,
                steer_rad=self.prev_steer,
                lap_dist_m=self.distance_traveled_this_lap,
                total_dist_m=self.total_distance,
                min_clearance_m=self.min_wall_clearance_this_lap,
                collisions=self.total_collisions,
            )

        if self.race_finished:
            return

        marker_array = MarkerArray()
        best_lap_str = f'{self.best_lap_time:.2f}s' if self.lap_times else '--.--s'
        text_marker = Marker()
        text_marker.header.frame_id = 'ego_racecar/base_link'
        text_marker.header.stamp = stamp
        text_marker.ns = 'lidar_race_hud'
        text_marker.id = 1
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.z = 1.6
        text_marker.scale.z = 0.42
        text_marker.color.r, text_marker.color.g, text_marker.color.b, text_marker.color.a = 0.2, 0.9, 1.0, 0.95
        text_marker.text = (
            f'[MAIN OVERTAKE]\n'
            f'LAP:  {self.current_lap}/{self.target_laps}\n'
            f'TIME: {elapsed:5.2f}s | DIST: {self.distance_traveled_this_lap:5.1f}m\n'
            f'BEST: {best_lap_str} | SPD: {self.current_vel:4.1f} m/s'
        )
        marker_array.markers.append(text_marker)
        self.hud_marker_pub.publish(text_marker)

        if len(self.trajectory_points) >= 2:
            traj_marker = Marker()
            traj_marker.header.frame_id = 'map'
            traj_marker.header.stamp = stamp
            traj_marker.ns = 'ftg_trajectory'
            traj_marker.id = 3
            traj_marker.type = Marker.LINE_STRIP
            traj_marker.action = Marker.ADD
            traj_marker.pose.orientation.w = 1.0
            traj_marker.scale.x = 0.10
            traj_marker.color.r, traj_marker.color.g, traj_marker.color.b, traj_marker.color.a = 1.0, 0.55, 0.05, 0.85
            traj_marker.points = self.trajectory_points
            marker_array.markers.append(traj_marker)
            self.traj_marker_pub.publish(traj_marker)
            self.path_pub.publish(self.path_msg)

        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = MainOvertakeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except (KeyboardInterrupt, Exception):
            pass


if __name__ == '__main__':
    main()
