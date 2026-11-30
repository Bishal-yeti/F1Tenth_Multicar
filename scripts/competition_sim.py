#!/usr/bin/env python3
"""
Headless competition harness (no ROS / RViz needed) for the F1Tenth Final Project.

  static  : ego alone on the edited map (static obstacles painted into the map)
  dynamic : ego + N slower robots ahead (5 m spacing), ego starts at the rear and must overtake

Every agent runs the same Follow-the-Gap core (controllers.lidar_race_core). Overtaking is measured
using unwrapped arc-length progress along the track centerline, and ANY agent collision fails the run.

Usage (from repo root):
  python3 scripts/competition_sim.py --mode static  --laps 10
  python3 scripts/competition_sim.py --mode dynamic --laps 10 --num-opp 3 --opp-max-speed 4.5 --opp-min-speed 2.5
"""
import argparse, csv, os, pickle, sys
import numpy as np
import gym, f110_gym  # noqa: F401

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'controllers'))
from controllers.lidar_race_core import RealLidarRaceCore, PACE_TRIMS  # noqa: E402
from controllers.main_overtake_core import MainOvertakeCore  # noqa: E402

ANG_MIN, ANG_INC = -2.35, 4.7 / 1080.0


def make_opp_core(max_speed=4.4, min_speed=2.4, scale=None):
    core = RealLidarRaceCore(adaptive_pace=False, side_guard=True)
    if scale is not None and scale > 0.0:
        t = dict(PACE_TRIMS[0])
        t['max_speed'] *= scale
        t['min_speed'] *= scale
        core.p.update(t)
    else:
        core.p['max_speed'] = max_speed
        core.p['min_speed'] = min_speed
    return core


def build_centerline(map_path, sx, sy, sth, static_pkl):
    """Build a closed Lap-1 centerline polyline (pts, arc, L) from static.pkl or a 1-lap solo pre-pass."""
    pts = None
    if os.path.exists(static_pkl):
        try:
            d = pickle.load(open(static_pkl, 'rb'))
            if d.get('map') == map_path:
                lap1 = [f[1][0][:2] for f in d['frames'] if f[2] == 1]
                if len(lap1) > 40:
                    pts = np.array(lap1)
        except Exception:
            pts = None

    if pts is None:
        env = gym.make('f110_gym:f110-v0', map=map_path, map_ext='.png', num_agents=1)
        obs, _, _, _ = env.reset(np.array([[sx, sy, sth]]))
        core = MainOvertakeCore()
        fwd = np.array([np.cos(sth), np.sin(sth)])
        start = np.array([sx, sy])
        prev_s, prev_pos, dist = 0.0, start.copy(), 0.0
        rec = []
        for step in range(15000):
            st, sp = core.step(obs['scans'][0], ANG_MIN, ANG_INC, obs['linear_vels_x'][0])
            obs, _, _, _ = env.step(np.array([[st, sp]]))
            pos = np.array([obs['poses_x'][0], obs['poses_y'][0]])
            dist += float(np.linalg.norm(pos - prev_pos))
            prev_pos = pos
            if step % 25 == 0:
                rec.append((float(pos[0]), float(pos[1])))
            s = float(np.dot(pos - start, fwd))
            lat = abs(float(np.dot(pos - start, np.array([-fwd[1], fwd[0]]))))
            if prev_s < 0.0 <= s and lat < 6.0 and dist > 100.0:
                break
            prev_s = s
        pts = np.array(rec)

    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(seg)])
    return pts, arc, float(arc[-1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=os.path.join(ROOT, 'src/f1tenth_gym_ros/maps/Sakhir_map_edited_01'))
    ap.add_argument('--mode', choices=['static', 'dynamic'], default='static')
    ap.add_argument('--laps', type=int, default=10)
    ap.add_argument('--num-opp', type=int, default=2)
    ap.add_argument('--spacing', type=float, default=5.0)
    ap.add_argument('--opp-max-speed', type=float, default=4.4)
    ap.add_argument('--opp-min-speed', type=float, default=2.4)
    ap.add_argument('--opp-scale', type=float, default=0.0, help='optional scale (>0 overrides max/min speed)')
    ap.add_argument('--ego-trim', type=int, default=0)
    ap.add_argument('--adaptive', action='store_true')
    ap.add_argument('--start', type=float, nargs=3, default=[31.0954, -23.2884, -2.635])
    ap.add_argument('--csv', default=None)
    ap.add_argument('--log', default=None, help='pickle with trajectories for scripts/render_video.py')
    ap.add_argument('--max-steps', type=int, default=200000)
    a = ap.parse_args()

    sx, sy, sth = a.start
    n_opp = a.num_opp if a.mode == 'dynamic' else 0
    poses = [[sx, sy, sth]]
    for i in range(1, n_opp + 1):
        d = a.spacing * i  # opponents are AHEAD of the ego (ego starts at the rear)
        poses.append([sx + d * np.cos(sth), sy + d * np.sin(sth), sth])
    n = 1 + n_opp

    static_pkl = os.path.join(ROOT, 'data/final_project/static.pkl')
    cl_pts, cl_arc, L = build_centerline(a.map, sx, sy, sth, static_pkl)

    def cl_s(xy):
        return float(cl_arc[int(np.argmin(((cl_pts - xy) ** 2).sum(axis=1)))])

    env = gym.make('f110_gym:f110-v0', map=a.map, map_ext='.png', num_agents=n)
    obs, _, _, _ = env.reset(np.array(poses))
    scale_arg = a.opp_scale if a.opp_scale > 0.0 else None
    cores = [MainOvertakeCore()] + [
        make_opp_core(a.opp_max_speed, a.opp_min_speed, scale_arg) for _ in range(n_opp)
    ]

    fwd = np.array([np.cos(sth), np.sin(sth)])
    start = np.array([sx, sy])
    prev_s = float(np.dot(np.array([obs['poses_x'][0], obs['poses_y'][0]]) - start, fwd))
    t = 0.0
    lap, lap_t0, dist, lap_d0 = 1, 0.0, 0.0, 0.0
    prev_pos = start.copy()
    min_clear, laps, collided = 999.0, [], False

    prog = [cl_s(np.array(poses[i][:2])) for i in range(n)]
    prev_cl = list(prog)
    first_overtake_t = [None] * n_opp
    overtake_counts = [0] * n_opp
    overtake_events = []  # list of (t, opp_idx, pass_num)
    frames = []

    for step in range(a.max_steps):
        acts = []
        for i in range(n):
            sc = obs['scans'][i]
            vx = obs['linear_vels_x'][i]
            if i == 0 and hasattr(cores[0], 'check_mid_lap_safety'):
                cores[0].check_mid_lap_safety(float(np.min(sc)))
            st, sp = cores[i].step(sc, ANG_MIN, ANG_INC, vx)
            acts.append([st, sp])
        obs, _, _, _ = env.step(np.array(acts))
        t += 0.01

        pos = np.array([obs['poses_x'][0], obs['poses_y'][0]])
        dist += float(np.linalg.norm(pos - prev_pos))
        prev_pos = pos
        min_clear = min(min_clear, float(np.min(obs['scans'][0])))

        # Check collisions across ALL agents (ego + all opponents)
        if np.any(env.collisions == 1.0):
            c_agents = np.where(env.collisions == 1.0)[0].tolist()
            details = []
            for ai in c_agents:
                other = int(env.sim.collision_idx[ai])
                kind = f'robot {other}' if other >= 0 else 'wall/obstacle'
                details.append(f'agent {ai} ({kind})')
            print(f'COLLISION [{", ".join(details)}] lap {lap} t={t:.2f}s pos=({pos[0]:.2f},{pos[1]:.2f})')
            collided = True
            break

        # True unwrapped track-centerline progress & overtaking check (every 0.1s)
        if step % 10 == 0:
            for i in range(n):
                s_now = cl_s(np.array([obs['poses_x'][i], obs['poses_y'][i]]))
                ds = s_now - prev_cl[i]
                if ds < -L / 2.0:
                    ds += L
                elif ds > L / 2.0:
                    ds -= L
                prog[i] += ds
                prev_cl[i] = s_now
            for k in range(n_opp):
                lead = prog[0] - prog[k + 1]
                passes = max(0, int((lead - 1.5) // L) + 1) if lead > 1.5 else 0
                if passes > overtake_counts[k]:
                    for pnum in range(overtake_counts[k] + 1, passes + 1):
                        overtake_events.append((round(t, 2), k + 1, pnum))
                        print(f'  >> t={t:6.1f}s ego OVERTOOK robot {k + 1} (pass #{pnum}, no contact)')
                    if first_overtake_t[k] is None:
                        first_overtake_t[k] = round(t, 2)
                    overtake_counts[k] = passes

        s = float(np.dot(pos - start, fwd))
        lat = abs(float(np.dot(pos - start, np.array([-fwd[1], fwd[0]]))))
        if prev_s < 0.0 <= s and lat < 6.0 and (dist - lap_d0) > 100.0:
            lt = t - lap_t0
            laps.append((lap, lt, dist - lap_d0, min_clear))
            print(f'Lap {lap:2d} | {lt:7.3f} s | {dist - lap_d0:7.1f} m | min clearance {min_clear:.3f} m')
            if a.adaptive:
                cores[0].advance_pace_trim(min_clear)
            lap += 1
            lap_t0 = t
            lap_d0 = dist
            min_clear = 999.0
            if lap > a.laps:
                break
        prev_s = s

        if a.log and step % 25 == 0:  # 4 Hz trajectory log used by scripts/render_video.py
            frames.append((
                t,
                [(float(obs['poses_x'][i]), float(obs['poses_y'][i]), float(obs['poses_theta'][i])) for i in range(n)],
                lap,
                t - lap_t0,
                [l[1] for l in laps],
                list(overtake_counts),
            ))

    end_laps = [round((prog[i] - cl_s(np.array(poses[i][:2]))) / L, 2) for i in range(n)]
    overtook_all = all(ft is not None for ft in first_overtake_t)
    ok = (not collided) and len(laps) >= a.laps and overtook_all
    print('\n' + '=' * 60)
    print(f'RESULT mode={a.mode} laps={len(laps)}/{a.laps} collision={collided} total={t:.1f}s')
    if n_opp:
        print(f'end_laps={end_laps} | first_overtake_t={first_overtake_t} | total_passes={overtake_counts}')
    if laps:
        print(f'best lap {min(l[1] for l in laps):.3f} s | mean {np.mean([l[1] for l in laps]):.3f} s')
    print('PASS' if ok else 'FAIL')

    if a.csv:
        os.makedirs(os.path.dirname(a.csv) or '.', exist_ok=True)
        with open(a.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['lap', 'time_s', 'distance_m', 'min_clearance_m'])
            w.writerows(laps)

    if a.log:
        os.makedirs(os.path.dirname(a.log) or '.', exist_ok=True)
        pickle.dump(
            dict(
                frames=frames,
                map=a.map,
                laps=laps,
                n=n,
                mode=a.mode,
                target=a.laps,
                overtakes=dict(
                    first_overtake_t=first_overtake_t,
                    overtake_counts=overtake_counts,
                    events=overtake_events,
                    end_laps=end_laps,
                ),
            ),
            open(a.log, 'wb'),
        )
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
