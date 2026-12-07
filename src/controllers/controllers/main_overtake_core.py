#!/usr/bin/env python3
"""
Dedicated Reactive Follow-the-Gap + Side-Wall Guard Overtaking Core for the Main (Ego) Car.

Designed for both Static-Obstacle and Dynamic-Overtaking (4-car) competition runs on Sakhir:
  1. Pure real-time 2D LiDAR perception (135 deg forward FOV, 5-beam smoothing, zero map/pose oracle).
  2. Disparity extender (car_width_safety = 0.36 m) + 0.44 m safety bubble so passing
     slower robots does not erase the corner exit gap.
  3. Velocity-scaled PD steering + kinematics braking & lateral-grip speed limits.
  4. Close-range side-wall & nose safety guard (side_guard_dist = 0.48 m) to prevent pinching
     walls when overtaking slower robots side-by-side.
"""

import numpy as np
from controllers.ftg_core import FollowGapCore, DEFAULTS, MAX_STEER
from controllers.lidar_race_core import apply_straightaway_drs

MAIN_OVERTAKE_DEFAULTS = dict(DEFAULTS)
MAIN_OVERTAKE_DEFAULTS.update(
    mode='ftg_pd',
    fov_angle_deg=135.0,
    bubble_radius=0.44,
    car_width_safety=0.36,
    inside_width_scale=1.0,
    gap_thresh=1.5,
    best_point_conv_size=80,
    use_weighted_center=0.08,
    gap_depth_weight=0.18,
    steer_gain=0.76,
    steer_deriv_gain=0.15,
    steer_smoothing=0.10,
    max_speed=11.0,
    min_speed=3.2,
    a_brake=6.2,
    a_lat_max=7.5,
    safety_margin=1.75,
    front_cone_half=17,
    exit_lookahead_blend=0.04,
    brake_entry_gain=0.13,
    deadband_rad=0.038,
    narrow_corridor_width=0.0,
    side_guard_dist=0.48,
    max_bubble_angle=0.58,
    hairpin_lock_mode='depth_gated',
    shield_enabled=True,
    shield_steer_enable=False,
    shield_r_safe=0.21,
    shield_h_speed_base=0.72,
    shield_h_speed_vel=0.14,
    shield_h_steer_base=0.55,
    shield_h_steer_vel=0.08,
    shield_a_decel=6.0,
    shield_stop_buf=0.30,
    shield_w_ftg=0.30,
    shield_w_prev=0.15,
    shield_v_floor=1.5,
    shield_min_gain=0.25,
    shield_front_stop=0.22,
)


class MainOvertakeCore(FollowGapCore):
    """Reactive Follow-the-Gap + Side-Wall Safety Guard Overtaking Controller for the Main Car."""

    def __init__(self, **params):
        p = dict(MAIN_OVERTAKE_DEFAULTS)
        self.side_guard_dist = float(p.pop('side_guard_dist'))
        if 'side_guard_dist' in params:
            self.side_guard_dist = float(params.pop('side_guard_dist'))
        p.update(params)
        super().__init__(**p)
        self.trim_label = 'OVERTAKE'

    def check_mid_lap_safety(self, min_range: float) -> bool:
        return False

    def advance_pace_trim(self, lap_min_clearance: float) -> int:
        return 0

    def step(self, ranges, angle_min, angle_inc, current_vel=0.0):
        raw = np.nan_to_num(np.asarray(ranges, dtype=np.float64), nan=0.0, posinf=30.0, neginf=0.0)
        if self.last_scan is not None and np.array_equal(raw, self.last_scan):
            return self.last_cmd

        steer, speed = super().step(raw, angle_min, angle_inc, current_vel)
        speed = apply_straightaway_drs(self, raw, steer, speed)

        if self.center_idx is not None:
            c = self.center_idx
            i15 = int(round(np.deg2rad(15.0) / angle_inc))
            i85 = int(round(np.deg2rad(85.0) / angle_inc))
            d_left = float(np.min(raw[c + i15:c + i85]))
            d_right = float(np.min(raw[c - i85:c - i15]))
            d_front = float(np.min(raw[c - i15:c + i15]))
            sg = self.side_guard_dist
            if d_left < sg and d_left < d_right:
                push = (sg - d_left) / 0.28 * 0.30
                steer = float(np.clip(steer - push, -MAX_STEER, MAX_STEER))
                speed = min(speed, max(2.2, speed * (d_left / sg)))
            elif d_right < sg and d_right < d_left:
                push = (sg - d_right) / 0.28 * 0.30
                steer = float(np.clip(steer + push, -MAX_STEER, MAX_STEER))
                speed = min(speed, max(2.2, speed * (d_right / sg)))
            if d_front < 1.2:
                speed = min(speed, max(2.0, 2.5 * d_front))
            self.last_cmd = (steer, speed)

        if self.p.get('shield_enabled', False):
            steer, speed = self.apply_arc_shield(raw, steer, speed, current_vel)

        return steer, speed
