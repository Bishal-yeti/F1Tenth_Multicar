#!/usr/bin/env python3
"""
Render an evidence video (track + oriented 4-wheel F1Tenth racecars + LAP COUNTER + LAP TIMER + lap-by-lap times)
from a trajectory log written by scripts/competition_sim.py --log.

  python3 scripts/render_video.py data/final_project/static.pkl videos/final_project_challenge1_static.mp4
Needs: matplotlib, numpy, pillow, ffmpeg.
"""
import pickle, subprocess, sys
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
from matplotlib.transforms import Affine2D
from PIL import Image

COLORS = ['#4d91ff', '#ff9119', '#26d959', '#d940e6']
NAMES = [
    'EGO (MainOvertake)',
    'Opp 1 (lidar_race_node)',
    'Opp 2 (lidar_race_node)',
    'Opp 3 (lidar_race_node)',
]

# Local-frame (base_link-centered) F1Tenth car silhouette: ~3.1m x 1.8m at full-track zoom
# so rectangular chassis, 4 wheels, rear wing, and LiDAR puck remain crisp and readable.
_CHASSIS_XY = np.array([
    [-1.40, -0.78],
    [ 1.05, -0.78],
    [ 1.50, -0.50],
    [ 1.50,  0.50],
    [ 1.05,  0.78],
    [-1.40,  0.78],
])
_WHEEL_OFFSETS = [
    ( 0.85,  0.90),  # front-left
    ( 0.85, -0.90),  # front-right
    (-0.90,  0.90),  # rear-left
    (-0.90, -0.90),  # rear-right
]
_WHEEL_BOX = np.array([[-0.38, -0.18], [0.38, -0.18], [0.38, 0.18], [-0.38, 0.18]])
_WING_XY = np.array([[-1.48, -0.82], [-1.22, -0.82], [-1.22, 0.82], [-1.48, 0.82]])
_LIDAR_XY = np.array([[0.32, -0.26], [0.84, -0.26], [0.84, 0.26], [0.32, 0.26]])
_NOSE_XY = np.array([[1.22, -0.44], [1.48, -0.44], [1.48, 0.44], [1.22, 0.44]])


def make_car_patches(ax, color, zbase=6):
    """Create oriented top-down 4-wheel F1Tenth racecar polygon parts."""
    parts = []
    for wx, wy in _WHEEL_OFFSETS:
        w = Polygon(_WHEEL_BOX + np.array([wx, wy]), closed=True, fc='#181c20', ec='#050505', lw=0.6, zorder=zbase)
        ax.add_patch(w)
        parts.append(w)
    body = Polygon(_CHASSIS_XY, closed=True, fc=color, ec='#101418', lw=0.9, zorder=zbase + 1)
    wing = Polygon(_WING_XY, closed=True, fc='#1c2128', ec='#050505', lw=0.5, zorder=zbase + 2)
    lidar = Polygon(_LIDAR_XY, closed=True, fc='#181c20', ec='#ffffff', lw=0.4, zorder=zbase + 2)
    nose = Polygon(_NOSE_XY, closed=True, fc='#ffffff', ec='none', alpha=0.85, zorder=zbase + 2)
    for p in (body, wing, lidar, nose):
        ax.add_patch(p)
        parts.append(p)
    return parts


def update_car_pose(ax, parts, x, y, th):
    tr = Affine2D().rotate(th).translate(x, y) + ax.transData
    for p in parts:
        p.set_transform(tr)


def draw_legend_car(ax, x, y, color):
    """Draw a tiny horizontal F1Tenth car icon in HUD axes coordinates."""
    s_x, s_y = 0.013, 0.011
    for wx, wy in [(-0.85, 0.85), (0.85, 0.85), (-0.85, -0.85), (0.85, -0.85)]:
        w = Polygon(_WHEEL_BOX * [s_x, s_y] + np.array([x + wx * s_x, y + wy * s_y]),
                    closed=True, fc='#0d1014', ec='none', transform=ax.transAxes)
        ax.add_patch(w)
    b = Polygon(_CHASSIS_XY * [s_x, s_y] + np.array([x, y]),
                closed=True, fc=color, ec='#0d1014', lw=0.6, transform=ax.transAxes)
    ax.add_patch(b)


def main(pkl, out, fps=20, skip=1):
    d = pickle.load(open(pkl, 'rb'))
    meta = yaml.safe_load(open(d['map'] + '.yaml'))
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    img = np.array(Image.open(d['map'] + '.png').convert('L'))
    h, w = img.shape
    ext = [ox, ox + w * res, oy, oy + h * res]
    frames, n, target = d['frames'][::skip], d['n'], d['target']

    fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor='#101418')
    ax = fig.add_axes([0.0, 0.0, 0.61, 1.0])
    ax.imshow(img, cmap='gray', extent=ext, origin='upper')
    ax.set_xlim(ox + 0.12 * w * res, ox + 0.92 * w * res)
    ax.set_ylim(oy + 0.03 * h * res, oy + 0.97 * h * res)
    ax.set_aspect('equal')
    ax.axis('off')

    trail, = ax.plot([], [], '-', lw=1.2, color=COLORS[0], alpha=0.6, zorder=4)
    cars = [make_car_patches(ax, COLORS[i], zbase=6 + i * 3) for i in range(n)]

    sx, sy, _ = frames[0][1][0]
    ax.plot([sx], [sy], 's', color='red', ms=5, zorder=5)
    ax.text(sx + 2, sy + 2.5, 'START / FINISH', color='red', fontsize=8, fontweight='bold')

    hud = fig.add_axes([0.61, 0, 0.39, 1.0])
    hud.axis('off')
    hud.set_facecolor('#101418')
    n_opp = max(0, n - 1)
    subtitle = (
        'STATIC OBSTACLES (1 robot car)' if d['mode'] == 'static'
        else f'DYNAMIC OBSTACLES\n({n} robot cars @ 5 m spacing, ego at rear)'
    )
    hud.text(
        0.04, 0.96,
        f'F1Tenth  Sakhir (edited map)\n{subtitle}',
        color='white', fontsize=12, va='top', fontweight='bold',
    )
    lapt = hud.text(0.04, 0.80, '', color='#22dd33', fontsize=29, va='top', fontweight='bold', family='monospace')
    curt = hud.text(0.04, 0.69, '', color='white', fontsize=23, va='top', family='monospace')
    overt = hud.text(0.04, 0.60, '', color='#55ccff', fontsize=11.5, va='top', fontweight='bold', family='monospace')
    info = hud.text(0.04, 0.53, '', color='#cccccc', fontsize=11.2, va='top', family='monospace')

    for i in range(n):
        ly = 0.13 - i * 0.036
        draw_legend_car(hud, 0.07, ly - 0.009, COLORS[i])
        hud.text(0.11, ly, NAMES[i], color=COLORS[i], fontsize=10.5, va='top', fontweight='bold')

    ff = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', '1280x720',
         '-r', str(fps), '-i', '-', '-pix_fmt', 'yuv420p', '-crf', '23', out],
        stdin=subprocess.PIPE,
    )
    xs, ys = [], []
    for frame in frames:
        t, poses, lap, lap_t, done = frame[:5]
        ov_counts = frame[5] if len(frame) > 5 else []
        for i in range(n):
            update_car_pose(ax, cars[i], poses[i][0], poses[i][1], poses[i][2])
        xs.append(poses[0][0])
        ys.append(poses[0][1])
        trail.set_data(xs[-400:], ys[-400:])

        shown = min(len(done) + 1, target)
        finished = len(done) >= target
        lapt.set_text(f'LAP  {len(done) if finished else shown} / {target}')
        curt.set_text(f'TIMER  {lap_t:7.2f} s' if not finished else f'TOTAL  {sum(done):7.2f} s')

        if d['mode'] == 'dynamic' and ov_counts:
            passed_robots = sum(1 for c in ov_counts if c > 0)
            total_passes = sum(ov_counts)
            overt.set_text(f'OVERTAKEN: {passed_robots}/{len(ov_counts)} robots ({total_passes} passes)')
        else:
            overt.set_text('')

        rows = [f'Lap {i + 1:2d}   {v:7.3f} s' for i, v in enumerate(done)]
        best = f'Best lap   {min(done):7.3f} s' if done else 'Best lap     --.-- s'
        info.set_text(best + f'\nSim time  {t:7.1f} s\n\n' + '\n'.join(rows[-10:]))
        fig.canvas.draw()
        ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())
    ff.stdin.close()
    ff.wait()
    print('wrote', out)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], *(int(x) for x in sys.argv[3:]))
