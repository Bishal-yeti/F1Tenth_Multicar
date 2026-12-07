"""
Pure-Python / NumPy core of the reactive Follow-the-Gap controller.

This module has NO ROS dependency, so the exact same code is used by:
  * the ROS 2 node (gap_node.py), and
  * the offline benchmark / tuning scripts (direct f1tenth_gym simulation).

Supported algorithm variants (selected with `mode`):
  'ftg_pd'    Follow-the-Gap + asymmetrical racing-line disparity extender +
              depth-weighted gap scoring + apex-biased convolved target +
              smoothed PD steering + physics-informed trail-braking & corner-exit
              lookahead speed profile.
  'ftg_pp'    Follow-the-Gap + disparity extender, pure-pursuit steering law
              (delta = atan(2 L sin(alpha) / Ld)) towards the gap target point.
  'disparity' Disparity-Extender gap follower: no bubble / max-gap search,
              drives towards the deepest reachable beam after disparity extension.
"""

import numpy as np


DEFAULTS = dict(
    mode='ftg_pd',
    # --- perception (10-lap collision-free verified on Sakhir_map and Zandvoort_map) ---
    preprocess_conv_size=5,
    max_lidar_dist=30.0,
    disparity_thresh=0.32,
    car_width_safety=0.33,
    inside_width_scale=1.0,       # symmetrical disparity margin for stable chicane transitions
    fov_angle_deg=140.0,
    bubble_radius=0.50,
    gap_thresh=1.5,
    best_point_conv_size=80,
    use_weighted_center=0.10,     # smooth apex target blend
    gap_depth_weight=0.18,        # score gaps by length * (mean_depth ** gap_depth_weight)
    # --- steering ---
    steer_gain=0.76,              # ftg_pd / disparity proportional gain
    steer_deriv_gain=0.16,        # ftg_pd derivative gain (per new unique scan)
    pp_lookahead_k=0.30,          # ftg_pp: Ld = clip(k * v, Ld_min, Ld_max)
    pp_lookahead_min=1.5,
    pp_lookahead_max=5.0,
    steer_smoothing=0.12,         # low-pass filter on steering command (clean straightaways & cornering)
    # --- speed (early trail-braking + chicane-safe kinematics) ---
    max_speed=18.0,               # high-speed straights unleashed
    min_speed=6.0,                # fast, stable corner rotation
    a_brake=7.95,
    a_lat_max=12.8,
    safety_margin=1.15,
    front_cone_half=17,
    exit_lookahead_blend=0.0,     # disabled false-acceleration in chicanes
    brake_entry_gain=0.12,        # early trail-braking proportional to corner closing rate * v
    deadband_rad=0.038,           # 2.18° straightaway deadband on v_lat
    narrow_corridor_width=0.0,    # 0.0 disables indoor hallway mode for race tracks like Sakhir
    max_bubble_angle=0.78,        # 0.78 keeps legacy solo time-attack behavior; 0.58 used in shielded multicar
    hairpin_lock_mode='orig',     # 'depth_gated', 'orig', or 'off'
    # --- Pure-LiDAR Two-Tier Kinematic Arc-Rollout Safety Shield ---
    shield_enabled=False,
    shield_steer_enable=True,
    shield_r_safe=0.21,
    shield_h_speed_base=0.85,
    shield_h_speed_vel=0.16,
    shield_h_steer_base=0.55,
    shield_h_steer_vel=0.08,
    shield_a_decel=6.0,
    shield_stop_buf=0.30,
    shield_w_ftg=0.30,
    shield_w_prev=0.15,
    shield_v_floor=1.3,
    shield_min_gain=0.25,
    shield_front_stop=0.34,
)

WHEELBASE = 0.3302
MAX_STEER = 0.4189


class FollowGapCore:
    def __init__(self, **params):
        p = dict(DEFAULTS)
        unknown = set(params) - set(p)
        if unknown:
            raise ValueError(f'Unknown parameters: {sorted(unknown)}')
        p.update(params)
        self.p = p
        self.prev_target_angle = 0.0
        self.prev_steer = 0.0
        self.prev_shield_steer = 0.0
        self.prev_front = 25.0
        self.last_scan = None
        self.last_cmd = (0.0, 0.0)
        self.last_debug = {}
        self._n = None

    # ------------------------------------------------------------------ setup
    def _setup(self, n, angle_min, angle_inc):
        self._n = n
        self.angle_min = angle_min
        self.angle_inc = angle_inc
        self.angles = angle_min + np.arange(n) * angle_inc
        fov = np.deg2rad(self.p['fov_angle_deg'] / 2.0)

        def idx(a):
            return int(np.clip(round((a - angle_min) / angle_inc), 10, n - 11))

        self.min_idx = int(np.clip(np.ceil((-fov - angle_min) / angle_inc), 0, n - 1))
        self.max_idx = int(np.clip(np.floor((fov - angle_min) / angle_inc), 1, n))
        self.l90, self.r90 = idx(np.pi / 2), idx(-np.pi / 2)
        self.l60, self.r60 = idx(np.deg2rad(60)), idx(np.deg2rad(-60))
        self.center_idx = n // 2

        # Precompute K=21 Ackermann arcs x M=11 distances (2-circle: center + front +0.16m)
        self._arc_deltas = np.linspace(-MAX_STEER, MAX_STEER, 21)
        self._arc_s = np.array(
            [0.18, 0.34, 0.52, 0.72, 0.94, 1.18, 1.46, 1.78, 2.15, 2.60, 3.20],
            dtype=np.float32,
        )
        self._arc_s_prev = np.concatenate([[0.0], self._arc_s[:-1]])
        k_n, m_n = len(self._arc_deltas), len(self._arc_s)
        ax = np.zeros((k_n, m_n), dtype=np.float32)
        ay = np.zeros((k_n, m_n), dtype=np.float32)
        afx = np.zeros((k_n, m_n), dtype=np.float32)
        afy = np.zeros((k_n, m_n), dtype=np.float32)
        for ki, d in enumerate(self._arc_deltas):
            if abs(d) < 1e-4:
                ax[ki, :], ay[ki, :] = self._arc_s, 0.0
                afx[ki, :], afy[ki, :] = self._arc_s + 0.16, 0.0
            else:
                R = WHEELBASE / np.tan(d)
                th = self._arc_s / R
                ax[ki, :] = R * np.sin(th)
                ay[ki, :] = R * (1.0 - np.cos(th))
                afx[ki, :] = ax[ki, :] + 0.16 * np.cos(th)
                afy[ki, :] = ay[ki, :] + 0.16 * np.sin(th)
        self._arc_xy = np.stack([ax.ravel(), ay.ravel()], axis=1).astype(np.float32)
        self._arc_norm2 = np.sum(self._arc_xy * self._arc_xy, axis=1, keepdims=True)
        self._arc_fxy = np.stack([afx.ravel(), afy.ravel()], axis=1).astype(np.float32)
        self._arc_fnorm2 = np.sum(self._arc_fxy * self._arc_fxy, axis=1, keepdims=True)
        self._arc_km = (k_n, m_n)

        # Min-pooling triplets over [-100 deg, +100 deg] so thin 1-beam obstacles are preserved
        fov_s = np.deg2rad(100.0)
        p_lo = int(np.clip(round((-fov_s - angle_min) / angle_inc), 0, max(0, n - 3)))
        p_hi = int(np.clip(round((fov_s - angle_min) / angle_inc), p_lo + 3, n))
        m_bins = (p_hi - p_lo) // 3
        self._pool_lo = p_lo
        self._pool_hi = p_lo + 3 * m_bins
        self._pool_bins = m_bins
        bin_angles = self.angles[self._pool_lo:self._pool_hi].reshape(m_bins, 3)
        self._pair_cos = np.cos(bin_angles).astype(np.float32)
        self._pair_sin = np.sin(bin_angles).astype(np.float32)
        self._pair_ar = np.arange(m_bins)

    # ----------------------------------------------------------- perception
    def preprocess_lidar(self, ranges):
        p = self.p
        proc = np.nan_to_num(np.asarray(ranges, dtype=np.float64),
                             nan=0.0, posinf=p['max_lidar_dist'], neginf=0.0)
        k = p['preprocess_conv_size']
        if k > 1:
            proc = np.convolve(proc, np.ones(k) / k, mode='same')
        return np.clip(proc, 0.0, p['max_lidar_dist'])

    def apply_disparity_extender(self, r):
        p = self.p
        out = r.copy()
        jumps = np.where(np.abs(np.diff(r)) > p['disparity_thresh'])[0]
        for i in jumps:
            if r[i] < r[i + 1]:          # obstacle edge on the right side of the jump
                d = max(r[i], 0.1)
                w = p['car_width_safety'] * (p['inside_width_scale'] if (i > self.center_idx) else 1.0)
                nb = int(np.ceil(np.arctan2(w, d) / self.angle_inc))
                e = min(len(out), i + 1 + nb)
                out[i + 1:e] = np.minimum(out[i + 1:e], d)
            else:
                d = max(r[i + 1], 0.1)
                w = p['car_width_safety'] * (p['inside_width_scale'] if (i < self.center_idx) else 1.0)
                nb = int(np.ceil(np.arctan2(w, d) / self.angle_inc))
                s = max(0, i + 1 - nb)
                out[s:i + 1] = np.minimum(out[s:i + 1], d)
        return out

    def find_max_gap(self, free):
        p = self.p
        ths = (p['gap_thresh'], min(1.1, p['gap_thresh']), 0.5, 0.0) if p['shield_enabled'] else (p['gap_thresh'], 0.5, 0.0)
        for th in ths:
            is_free = free > th
            if np.any(is_free):
                break
        padded = np.concatenate(([False], is_free, [False]))
        starts = np.where(padded[1:] & ~padded[:-1])[0]
        ends = np.where(~padded[1:] & padded[:-1])[0]
        if len(starts) == 0:
            c = len(free) // 2
            return c - 1, c + 1
        lengths = (ends - starts).astype(np.float64)
        w = p['gap_depth_weight']
        if w > 0.0:
            depth = np.array([free[s:e].mean() for s, e in zip(starts, ends)])
            score = lengths * (depth ** w)
        else:
            score = lengths

        # Directional consistency: when actively cornering, penalize gaps on the opposite
        # hemisphere that would cause violent pendulum oscillations or bite dead-end runoff bait
        if abs(self.prev_steer) > 0.08 and len(starts) > 1:
            gap_angles = np.array([self.angles[(s + e) // 2] for s, e in zip(starts, ends)])
            delta_angles = np.abs(gap_angles - self.prev_target_angle)
            align_factors = np.maximum(0.25, np.cos(delta_angles / 2.0)) ** 2
            score = score * align_factors

        k = int(np.argmax(score))
        return int(starts[k]), int(ends[k])

    def find_best_point(self, s, e, r):
        p = self.p
        g = r[s:e]
        if len(g) == 0:
            return len(r) // 2
        k = p['best_point_conv_size']
        if len(g) >= k:
            peak = s + int(np.argmax(np.convolve(g, np.ones(k) / k, mode='same')))
        else:
            peak = s + int(np.argmax(g))
        lam = p['use_weighted_center']
        best = int(round((1 - lam) * peak + lam * 0.5 * (s + e)))
        return int(np.clip(best, s, max(s, e - 1)))

    # --------------------------------------------------------------- control
    def step(self, ranges, angle_min, angle_inc, current_vel):
        """Return (steering_angle [rad], speed [m/s]) for one LiDAR scan."""
        p = self.p
        raw = np.nan_to_num(np.asarray(ranges, dtype=np.float64),
                            nan=0.0, posinf=30.0, neginf=0.0)
        if self._n != len(raw):
            self._setup(len(raw), angle_min, angle_inc)

        # The ROS bridge re-publishes the same scan at 250 Hz between 100 Hz physics
        # steps; reuse the previous command so the derivative term stays consistent.
        if self.last_scan is not None and np.array_equal(raw, self.last_scan):
            return self.last_cmd
        self.last_scan = raw

        # Local corridor width (min of 60 and 90 deg side sectors)
        left = min(np.median(raw[self.l90 - 10:self.l90 + 10]), np.median(raw[self.l60 - 10:self.l60 + 10]))
        right = min(np.median(raw[self.r90 - 10:self.r90 + 10]), np.median(raw[self.r60 - 10:self.r60 + 10]))
        corridor = left + right
        narrow = corridor < p['narrow_corridor_width']

        proc = self.apply_disparity_extender(self.preprocess_lidar(raw))
        fov = np.zeros_like(proc)
        fov[self.min_idx:self.max_idx] = proc[self.min_idx:self.max_idx]

        ci = self.min_idx + int(np.argmin(proc[self.min_idx:self.max_idx]))
        closest = max(fov[ci], 0.1)

        if p['mode'] == 'disparity':
            k = max(3, p['best_point_conv_size'] // 2)
            sm = np.convolve(fov, np.ones(k) / k, mode='same')
            sm[:self.min_idx] = 0.0
            sm[self.max_idx:] = 0.0
            best = int(np.argmax(sm))
        else:
            bub = p['bubble_radius'] if not narrow else min(p['bubble_radius'], 0.30)
            bub_angle = min(np.arctan2(bub, max(closest, 0.36)), p['max_bubble_angle'])
            nb = int(np.ceil(bub_angle / self.angle_inc))
            fov[max(self.min_idx, ci - nb):min(self.max_idx, ci + nb + 1)] = 0.0
            s, e = self.find_max_gap(fov)
            best = self.find_best_point(s, e, fov)

        alpha = float(self.angles[best])
        hl = p['hairpin_lock_mode']
        if hl == 'depth_gated':
            prev_idx = int(np.clip(round((self.prev_target_angle - self.angle_min) / self.angle_inc),
                                   self.min_idx, self.max_idx - 1))
            prev_depth = float(proc[prev_idx])
            if (prev_depth > 1.8 and prev_depth > 0.70 * float(proc[best]) and
                    abs(alpha - self.prev_target_angle) > 1.30 and abs(self.prev_steer) > 0.15):
                alpha = float(np.clip(alpha, self.prev_target_angle - 0.40, self.prev_target_angle + 0.40))
        elif hl == 'orig':
            if abs(alpha - self.prev_target_angle) > 1.35 and abs(self.prev_steer) > 0.20 and closest < 1.15:
                alpha = self.prev_target_angle
            elif abs(alpha - self.prev_target_angle) > 1.30 and abs(self.prev_steer) > 0.15:
                alpha = float(np.clip(alpha, self.prev_target_angle - 0.40, self.prev_target_angle + 0.40))

        # ----- steering law
        if p['mode'] == 'ftg_pp':
            ld = float(np.clip(p['pp_lookahead_k'] * current_vel,
                               p['pp_lookahead_min'], p['pp_lookahead_max']))
            ld = min(ld, max(proc[best], 0.5))
            steer = np.arctan2(2.0 * WHEELBASE * np.sin(alpha), ld)
        else:
            if narrow and abs(alpha) > 0.25:
                g = 1.35
            else:
                g = float(np.clip(1.0 - 0.03 * max(0.0, current_vel - 6.0), 0.55, 1.0))
            steer = p['steer_gain'] * g * alpha + p['steer_deriv_gain'] * (alpha - self.prev_target_angle)
        a = p['steer_smoothing']
        if a > 0.0:
            steer = (1 - a) * steer + a * self.prev_steer
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        self.prev_target_angle = alpha
        self.prev_steer = steer

        # ----- speed profile (early trail-braking + corner-exit lookahead boost)
        c, h = self.center_idx, p['front_cone_half']
        front = float(np.percentile(proc[c - h:c + h], 25))
        si = int(np.clip(c + steer / self.angle_inc, self.min_idx, self.max_idx - 1))
        sdist = float(np.percentile(proc[max(0, si - 15):si + 15], 25))
        tdist = float(np.percentile(proc[max(0, best - 12):min(len(proc), best + 12)], 30))

        closing_rate = max(0.0, self.prev_front - front)
        self.prev_front = front

        if narrow:
            vmin, vmax, ab, al, margin = 1.8, 6.0, 2.8, 2.5, 2.8
            d_avail = max(0.0, min(front, 1.1 * sdist) - margin)
            eff = max(abs(steer), 0.75 * abs(alpha))
            wall = float(np.clip((closest - 0.25) / 0.5, 0.5, 1.0))
        else:
            vmin, vmax, ab, al, margin = (
                p['min_speed'], p['max_speed'], p['a_brake'], p['a_lat_max'], p['safety_margin']
            )
            dynamic_margin = margin + p['brake_entry_gain'] * closing_rate * current_vel
            if abs(alpha) < 0.20 and abs(steer) < 0.18 and front > 10.0 and tdist > 14.0:
                blend = p['exit_lookahead_blend']
                eff_front = (1.0 - blend) * front + blend * min(tdist, sdist * 1.25)
            else:
                eff_front = front
            d_avail = max(0.0, min(eff_front, 1.15 * sdist) - dynamic_margin)
            eff = max(abs(steer), 0.72 * abs(alpha))

        v_brake = np.sqrt(vmin ** 2 + 2.0 * ab * d_avail)
        if narrow:
            v_lat = np.sqrt(al / (np.tan(min(eff, MAX_STEER)) / WHEELBASE)) if eff > 0.015 else vmax
        else:
            curv_eff = max(0.0, eff - p.get('deadband_rad', 0.038))
            v_lat = np.sqrt(al / (np.tan(min(curv_eff, MAX_STEER)) / WHEELBASE)) if curv_eff > 0.01 else vmax

        base_speed = min(vmax, max(vmin, min(v_brake, v_lat)))

        # Infallible active wall proximity safety dampener (allows smooth rotation if tight to wall)
        closest_all = max(np.min(raw[self.min_idx:self.max_idx]), 0.1)
        if closest_all < 0.55:
            wall_factor = float(np.clip((closest_all - 0.20) / 0.35, 0.55, 1.0))
            speed = float(max(min(3.2, vmin), base_speed * wall_factor))
        else:
            speed = float(base_speed)

        self.last_cmd = (steer, speed)
        self.last_debug = dict(best_idx=best, best_dist=float(proc[best]), target_angle=alpha,
                               closest=closest_all, corridor=corridor)
        return self.last_cmd

    def apply_arc_shield(self, raw, steer_ftg, speed_ftg, current_vel):
        """Apply Two-Tier 2-Circle Pure-LiDAR Kinematic Arc-Rollout Safety Shield."""
        p = self.p
        if (not p['shield_enabled']) or self._n is None:
            return steer_ftg, speed_ftg

        pair_r = raw[self._pool_lo:self._pool_hi].reshape(self._pool_bins, 3)
        argmin = np.argmin(pair_r, axis=1)
        pool_r = pair_r[self._pair_ar, argmin]
        mask = (pool_r > 0.05) & (pool_r < 4.2)
        if not np.any(mask):
            self.prev_shield_steer = steer_ftg
            self.prev_steer = steer_ftg
            self.last_cmd = (steer_ftg, speed_ftg)
            return self.last_cmd

        pr = pool_r[mask].astype(np.float32)
        par = self._pair_ar[mask]
        pam = argmin[mask]
        ox = pr * self._pair_cos[par, pam]
        oy = pr * self._pair_sin[par, pam]
        oxy = np.stack([ox, oy], axis=0)
        o_norm2 = (pr * pr)[None, :]

        d2_mat = self._arc_norm2 + o_norm2 - 2.0 * (self._arc_xy @ oxy)
        d2_fmat = self._arc_fnorm2 + o_norm2 - 2.0 * (self._arc_fxy @ oxy)
        d2_mat = np.minimum(d2_mat, d2_fmat)

        k_n, m_n = self._arc_km
        d2_min = np.maximum(np.min(d2_mat, axis=1).reshape(k_n, m_n), 0.0)
        r_safe = p['shield_r_safe']
        bad = d2_min < (r_safe * r_safe)
        any_bad = np.any(bad, axis=1)
        first_bad = np.argmax(bad, axis=1)
        free_dist = np.where(~any_bad, float(self._arc_s[-1]), np.where(first_bad == 0, 0.0, self._arc_s_prev[first_bad]))

        i6 = int(round(np.deg2rad(6.0) / self.angle_inc))
        raw_front_cone = float(np.min(raw[max(0, self.center_idx - i6):min(len(raw), self.center_idx + i6 + 1)]))
        k_ftg = int(np.argmin(np.abs(self._arc_deltas - steer_ftg)))

        h_speed = min(3.2, p['shield_h_speed_base'] + p['shield_h_speed_vel'] * current_vel)
        h_steer = min(1.8, p['shield_h_steer_base'] + p['shield_h_steer_vel'] * current_vel)
        f_ftg = float(free_dist[k_ftg])

        if f_ftg >= h_speed:
            steer, speed = steer_ftg, speed_ftg
        else:
            v_floor = p['shield_v_floor'] if raw_front_cone > p['shield_front_stop'] else 0.0
            if (not p['shield_steer_enable']) or f_ftg >= h_steer or float(np.max(free_dist)) < f_ftg + p['shield_min_gain']:
                d_stop = max(0.0, f_ftg - 0.35)
                v_arc = float(np.sqrt(max(0.0, 2.0 * p['shield_a_decel'] * d_stop)))
                steer, speed = steer_ftg, min(speed_ftg, max(v_floor, v_arc))
            else:
                near_clear = np.minimum(np.sqrt(np.min(d2_min[:, :5], axis=1)), 1.0)
                score = (
                    free_dist
                    + 0.35 * near_clear
                    - p['shield_w_ftg'] * np.abs(self._arc_deltas - steer_ftg)
                    - p['shield_w_prev'] * np.abs(self._arc_deltas - self.prev_shield_steer)
                )
                k_best = int(np.argmax(score))
                steer = float(self._arc_deltas[k_best])
                f_best = float(free_dist[k_best])
                d_stop = max(0.0, f_best - p['shield_stop_buf'])
                v_arc = float(np.sqrt(max(0.0, 2.0 * p['shield_a_decel'] * d_stop)))
                speed = min(speed_ftg, max(v_floor, v_arc))

        self.prev_shield_steer = steer
        self.prev_steer = steer
        self.last_cmd = (steer, speed)
        return self.last_cmd
