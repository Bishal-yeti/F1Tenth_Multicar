#!/usr/bin/env python3
"""
Render a true-to-scale evidence video (full track + 1:1 default 0.58m x 0.31m F1Tenth racecars
+ 12m x 12m Ego Follow-Cam inset + LAP COUNTER + LAP TIMER + lap-by-lap table)
from a trajectory log written by scripts/competition_sim.py --log.

  python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4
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

# Exact default physical F1Tenth car dimensions matching f110_gym (0.58m x 0.31m) & URDF xacros
_CHASSIS_XY = np.array([
    [-0.18, -0.102],
    [ 0.28, -0.102],
    [ 0.35, -0.072],
    [ 0.35,  0.072],
    [ 0.28,  0.102],
    [-0.18,  0.102],
])
_WHEEL_OFFSETS = [
    ( 0.24,  0.125),  # front-left
    ( 0.24, -0.125),  # front-right
    (-0.09,  0.125),  # rear-left
    (-0.09, -0.125),  # rear-right
]
_WHEEL_BOX = np.array([[-0.051, -0.020], [0.051, -0.020], [0.051, 0.020], [-0.051, 0.020]])
_LIDAR_XY = np.array([[0.15, -0.028], [0.21, -0.028], [0.21, 0.028], [0.15, 0.028]])


def make_car_patches(ax, color, zbase=6, edge_lw=0.6):
    """Create exact-scale (0.58m x 0.31m) top-down 4-wheel F1Tenth racecar polygon parts."""
    parts = []
    for wx, wy in _WHEEL_OFFSETS:
        w = Polygon(_WHEEL_BOX + np.array([wx, wy]), closed=True, fc='#181c20', ec='#050505', lw=0.4, zorder=zbase)
        ax.add_patch(w)
        parts.append(w)
    body = Polygon(_CHASSIS_XY, closed=True, fc=color, ec='#0d1117', lw=edge_lw, zorder=zbase + 1)
    lidar = Polygon(_LIDAR_XY, closed=True, fc='#181c20', ec='#ffffff', lw=0.4, zorder=zbase + 2)
    for p in (body, lidar):
        ax.add_patch(p)
        parts.append(p)
    return parts


def update_car_pose(ax, parts, x, y, th):
    tr = Affine2D().rotate(th).translate(x, y) + ax.transData
    for p in parts:
        p.set_transform(tr)


def draw_legend_car(ax, x, y, color):
    """Draw a small properly proportioned 4-wheel F1Tenth car icon in HUD axes coordinates."""
    s_x, s_y = 0.055, 0.065
    for wx, wy in _WHEEL_OFFSETS:
        w = Polygon(_WHEEL_BOX * [s_x, s_y] + np.array([x + wx * s_x, y + wy * s_y]),
                    closed=True, fc='#0d1014', ec='none', transform=ax.transAxes)
        ax.add_patch(w)
    b = Polygon(_CHASSIS_XY * [s_x, s_y] + np.array([x, y]),
                closed=True, fc=color, ec='#0d1014', lw=0.5, transform=ax.transAxes)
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

    # Left: Full Track Overview (cars rendered at exact 1:1 0.58m x 0.31m physical size)
    ax = fig.add_axes([0.0, 0.0, 0.56, 1.0])
    ax.imshow(img, cmap='gray', extent=ext, origin='upper')
    ax.set_xlim(ox + 0.12 * w * res, ox + 0.92 * w * res)
    ax.set_ylim(oy + 0.03 * h * res, oy + 0.97 * h * res)
    ax.set_aspect('equal')
    ax.axis('off')

    full_trails = [
        ax.plot([], [], '-', lw=(1.1 if i == 0 else 0.8), color=COLORS[i],
                alpha=(0.75 if i == 0 else 0.55), zorder=(5 if i == 0 else 4))[0]
        for i in range(n)
    ]
    full_cars = [make_car_patches(ax, COLORS[i], zbase=6 + i * 3, edge_lw=0.5) for i in range(n)]

    sx, sy, _ = frames[0][1][0]
    ax.plot([sx], [sy], 's', color='red', ms=4, zorder=5)
    ax.text(sx + 1.8, sy + 2.2, 'START / FINISH', color='red', fontsize=7.8, fontweight='bold')

    # Right HUD Canvas
    hud = fig.add_axes([0.56, 0.0, 0.44, 1.0])
    hud.axis('off')
    hud.set_facecolor('#101418')
    subtitle = (
        'STATIC OBSTACLES (1 robot car)' if d['mode'] == 'static'
        else f'DYNAMIC OBSTACLES ({n} cars @ 5 m spacing, ego at rear)'
    )
    hud.text(
        0.04, 0.97,
        f'F1Tenth  Sakhir (edited map)\n{subtitle}',
        color='white', fontsize=11.5, va='top', fontweight='bold',
    )
    lapt = hud.text(0.04, 0.87, '', color='#22dd33', fontsize=25, va='top', fontweight='bold', family='monospace')
    curt = hud.text(0.50, 0.865, '', color='white', fontsize=17, va='top', family='monospace')
    overt = hud.text(0.04, 0.785, '', color='#55ccff', fontsize=10.5, va='top', fontweight='bold', family='monospace')

    # Close-up Follow-Cam (256x256 px, 12m x 12m around Ego @ exact 1:1 default car scale)
    zoom = fig.add_axes([0.58, 0.34, 0.20, 0.355])
    zoom.imshow(img, cmap='gray', extent=ext, origin='upper')
    zoom.set_aspect('equal')
    zoom.set_xticks([])
    zoom.set_yticks([])
    for sp in zoom.spines.values():
        sp.set_edgecolor('#4b5563')
        sp.set_linewidth(1.2)
    zoom.plot([sx], [sy], 's', color='red', ms=4, zorder=4)
    zoom_trails = [
        zoom.plot([], [], '-', lw=(1.6 if i == 0 else 1.2), color=COLORS[i],
                  alpha=0.7, zorder=4)[0]
        for i in range(n)
    ]
    zoom_cars = [make_car_patches(zoom, COLORS[i], zbase=6 + i * 3, edge_lw=0.8) for i in range(n)]
    hud.text(0.045, 0.72, 'EGO FOLLOW-CAM (12m x 12m, 1:1 scale)', color='#9ca3af',
             fontsize=8.2, va='top', fontweight='bold', family='monospace')

    info = hud.text(0.53, 0.72, '', color='#d1d5db', fontsize=10.0, va='top', family='monospace')

    for i in range(n):
        ly = 0.26 - i * 0.048
        draw_legend_car(hud, 0.07, ly - 0.011, COLORS[i])
        hud.text(0.13, ly, NAMES[i], color=COLORS[i], fontsize=10.2, va='top', fontweight='bold')

    ff = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', '1280x720',
         '-r', str(fps), '-i', '-', '-pix_fmt', 'yuv420p', '-crf', '22', out],
        stdin=subprocess.PIPE,
    )
    hist_x = [[] for _ in range(n)]
    hist_y = [[] for _ in range(n)]
    half_box = 6.0  # 12m x 12m close-up follow window

    for frame in frames:
        t, poses, lap, lap_t, done = frame[:5]
        ov_counts = frame[5] if len(frame) > 5 else []

        for i in range(n):
            px, py, pth = poses[i]
            hist_x[i].append(px)
            hist_y[i].append(py)
            tail = 400 if i == 0 else 80
            full_trails[i].set_data(hist_x[i][-tail:], hist_y[i][-tail:])
            zoom_trails[i].set_data(hist_x[i][-120:], hist_y[i][-120:])
            update_car_pose(ax, full_cars[i], px, py, pth)
            update_car_pose(zoom, zoom_cars[i], px, py, pth)

        ex, ey, _ = poses[0]
        zoom.set_xlim(ex - half_box, ex + half_box)
        zoom.set_ylim(ey - half_box, ey + half_box)

        shown = min(len(done) + 1, target)
        finished = len(done) >= target
        lapt.set_text(f'LAP {len(done) if finished else shown}/{target}')
        curt.set_text(f'TIMER {lap_t:6.2f} s' if not finished else f'TOTAL {sum(done):6.2f} s')

        if d['mode'] == 'dynamic' and ov_counts:
            passed_robots = sum(1 for c in ov_counts if c > 0)
            total_passes = sum(ov_counts)
            overt.set_text(f'OVERTAKEN: {passed_robots}/{len(ov_counts)} robots ({total_passes} passes)')
        else:
            overt.set_text('STATIC CHALLENGE: 0 collisions')

        rows = [f'Lap {i + 1:2d}  {v:7.3f} s' for i, v in enumerate(done)]
        best = f'Best  {min(done):7.3f} s' if done else 'Best    --.-- s'
        info.set_text(best + f'\nSim   {t:7.1f} s\n\n' + '\n'.join(rows[-10:]))
        fig.canvas.draw()
        ff.stdin.write(np.asarray(fig.canvas.buffer_rgba()).tobytes())

    ff.stdin.close()
    ff.wait()
    print('wrote', out)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], *(int(x) for x in sys.argv[3:]))
