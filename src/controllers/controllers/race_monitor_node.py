#!/usr/bin/env python3
"""
Dedicated Fixed-Size Multi-Car Live Telemetry & Lap-Wise Monitor Window (`race_monitor_node`).

Subscribes to odometry and LiDAR scans for all active F1Tenth cars (1 car in `static` /
`static_lidar` mode, 4 cars in `dynamic` mode), computes signed start/finish plane-crossing
lap times for every car independently, writes lap-wise CSV records, and renders a unified
fixed-size dark-mode Tkinter dashboard + filterable lap table so the terminal stays clean.
"""

import csv
import math
import os
import signal
import sys
import threading
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


CAR_SPECS = [
    {
        'key': 'ego',
        'label': 'Ego',
        'color': '#38bdf8',
        'bg_tag': '#0c233a',
        'odom_topic': '/ego_racecar/odom',
        'scan_topic': '/scan',
    },
    {
        'key': 'opp1',
        'label': 'Opp 1',
        'color': '#fb923c',
        'bg_tag': '#2b190d',
        'odom_topic': '/opp_racecar/odom',
        'scan_topic': '/opp_scan',
    },
    {
        'key': 'opp2',
        'label': 'Opp 2',
        'color': '#4ade80',
        'bg_tag': '#0d2618',
        'odom_topic': '/opp_racecar2/odom',
        'scan_topic': '/opp_scan2',
    },
    {
        'key': 'opp3',
        'label': 'Opp 3',
        'color': '#c084fc',
        'bg_tag': '#211333',
        'odom_topic': '/opp_racecar3/odom',
        'scan_topic': '/opp_scan3',
    },
]

CSV_HEADER = [
    'car',
    'controller',
    'lap_number',
    'lap_time_sec',
    'best_lap_sec',
    'avg_lap_sec',
    'delta_prev_sec',
    'lap_distance_m',
    'peak_speed_mps',
    'min_clearance_m',
    'sim_time_sec',
]


class CarTracker:
    """Tracks live kinematics and signed start/finish plane-crossing laps for one vehicle."""

    def __init__(self, key: str, label: str, controller_name: str, color: str, target_laps: int = 10):
        self.key = key
        self.label = label
        self.controller_name = controller_name
        self.color = color
        self.target_laps = int(target_laps)

        self.status = 'WAITING'
        self.start_pose = None
        self.prev_s = None
        self.prev_pose = None
        self.left_start_zone = False
        self.lap_start_time = None
        self.completed_laps = 0
        self.current_lap_time = 0.0
        self.speed_mps = 0.0
        self.peak_speed_lap = 0.0
        self.lap_dist_m = 0.0
        self.total_dist_m = 0.0
        self.min_clear_lap = float('inf')
        self.best_lap_time = None
        self.avg_lap_time = None
        self.lap_times = []
        self.last_sim_time = 0.0

    def update_scan(self, ranges) -> None:
        """Update minimum LiDAR obstacle clearance within the current lap."""
        arr = np.asarray(ranges, dtype=np.float64)
        valid = arr[(arr > 0.05) & (arr < 30.0)]
        if valid.size > 0:
            self.min_clear_lap = min(self.min_clear_lap, float(np.min(valid)))

    def update_odom(self, x: float, y: float, yaw: float, vx: float, vy: float, t_sim: float):
        """Process one odometry sample and return a completed-lap record dict if a lap closed."""
        self.last_sim_time = float(t_sim)
        self.speed_mps = float(math.hypot(vx, vy))
        self.peak_speed_lap = max(self.peak_speed_lap, self.speed_mps)

        if self.start_pose is None:
            self.start_pose = (float(x), float(y), float(yaw))
            self.prev_s = 0.0
            self.prev_pose = (float(x), float(y))
            self.lap_start_time = float(t_sim)
            self.status = 'RACING'
            return None

        step_dist = float(math.hypot(x - self.prev_pose[0], y - self.prev_pose[1]))
        if step_dist > 5.0:
            self.start_pose = (float(x), float(y), float(yaw))
            self.prev_s = 0.0
            self.prev_pose = (float(x), float(y))
            self.left_start_zone = False
            self.lap_start_time = float(t_sim)
            self.lap_dist_m = 0.0
            self.current_lap_time = 0.0
            self.peak_speed_lap = self.speed_mps
            self.min_clear_lap = float('inf')
            return None

        self.lap_dist_m += step_dist
        self.total_dist_m += step_dist
        self.prev_pose = (float(x), float(y))

        elapsed = float(t_sim - (self.lap_start_time if self.lap_start_time is not None else t_sim))
        self.current_lap_time = elapsed

        x0, y0, yaw0 = self.start_pose
        dx, dy = x - x0, y - y0
        dist_to_start = math.hypot(dx, dy)
        fx, fy = math.cos(yaw0), math.sin(yaw0)
        s_along = dx * fx + dy * fy
        lat_offset = abs(-dx * fy + dy * fx)
        crossed_line = self.prev_s is not None and (self.prev_s < 0.0 <= s_along)
        self.prev_s = s_along

        if dist_to_start > 8.0 and self.lap_dist_m > 150.0:
            self.left_start_zone = True

        yaw_diff = abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
        if (
            self.status != 'FINISHED'
            and self.left_start_zone
            and crossed_line
            and lat_offset < 6.0
            and elapsed > 20.0
            and self.lap_dist_m > 280.0
            and yaw_diff < 1.3
        ):
            self.completed_laps += 1
            prev_lap = self.lap_times[-1] if self.lap_times else elapsed
            delta_prev = prev_lap - elapsed if self.lap_times else 0.0
            self.lap_times.append(elapsed)
            self.best_lap_time = min(self.lap_times)
            self.avg_lap_time = float(sum(self.lap_times) / len(self.lap_times))
            min_clear = self.min_clear_lap if math.isfinite(self.min_clear_lap) else 0.0
            is_best = abs(elapsed - self.best_lap_time) < 1e-6

            row = {
                'car_key': self.key,
                'car': self.label,
                'controller': self.controller_name,
                'lap_number': self.completed_laps,
                'lap_time_sec': elapsed,
                'best_lap_sec': self.best_lap_time,
                'avg_lap_sec': self.avg_lap_time,
                'delta_prev_sec': delta_prev,
                'lap_distance_m': self.lap_dist_m,
                'peak_speed_mps': self.peak_speed_lap,
                'min_clearance_m': min_clear,
                'sim_time_sec': float(t_sim),
                'is_best': is_best,
            }

            self.left_start_zone = False
            self.lap_start_time = float(t_sim)
            self.lap_dist_m = 0.0
            self.current_lap_time = 0.0
            self.peak_speed_lap = self.speed_mps
            self.min_clear_lap = float('inf')

            if self.completed_laps >= self.target_laps and self.key == 'ego':
                self.status = 'FINISHED'
            return row

        return None

    def snapshot(self) -> dict:
        """Return a thread-safe plain dict of current card telemetry."""
        return {
            'key': self.key,
            'label': self.label,
            'controller': self.controller_name,
            'color': self.color,
            'status': self.status,
            'completed_laps': self.completed_laps,
            'target_laps': self.target_laps,
            'current_lap_time': self.current_lap_time,
            'speed_mps': self.speed_mps,
            'peak_speed_lap': self.peak_speed_lap,
            'lap_dist_m': self.lap_dist_m,
            'total_dist_m': self.total_dist_m,
            'min_clear_lap': self.min_clear_lap if math.isfinite(self.min_clear_lap) else None,
            'best_lap_time': self.best_lap_time,
            'avg_lap_time': self.avg_lap_time,
        }


class RaceMonitorNode(Node):
    """Multi-car telemetry monitor collecting lap-wise metrics across 1 to 4 F1Tenth cars."""

    def __init__(self):
        super().__init__('race_monitor_node')

        self.declare_parameter('mode', 'dynamic')
        self.declare_parameter('map_name', 'Sakhir_map_edited_01')
        self.declare_parameter('num_cars', 4)
        self.declare_parameter('target_laps', 10)
        self.declare_parameter('csv_log_path', 'data/final_project/ros_multicar_all_cars_laps.csv')

        self.mode = str(self.get_parameter('mode').value)
        self.map_name = str(self.get_parameter('map_name').value)
        self.num_cars = max(1, min(4, int(self.get_parameter('num_cars').value)))
        self.target_laps = int(self.get_parameter('target_laps').value)
        self.csv_log_path = str(self.get_parameter('csv_log_path').value)

        self._lock = threading.Lock()
        self._sim_t0 = None
        self._latest_sim_elapsed = 0.0
        self._lap_rows = []
        self._rows_version = 0

        self.trackers = {}
        self.car_order = []
        self._scan_counts = {}
        for idx in range(self.num_cars):
            spec = dict(CAR_SPECS[idx])
            ctrl = (
                'lidar_race_node'
                if (idx > 0 or self.mode == 'static_lidar')
                else 'main_overtake_node'
            )
            tracker = CarTracker(
                key=spec['key'],
                label=spec['label'],
                controller_name=ctrl,
                color=spec['color'],
                target_laps=self.target_laps,
            )
            self.trackers[spec['key']] = tracker
            self.car_order.append(spec['key'])
            self._scan_counts[spec['key']] = 0

            self.create_subscription(
                Odometry,
                spec['odom_topic'],
                lambda msg, k=spec['key']: self._on_odom(msg, k),
                10,
            )
            self.create_subscription(
                LaserScan,
                spec['scan_topic'],
                lambda msg, k=spec['key']: self._on_scan(msg, k),
                1,
            )

    def _on_scan(self, msg: LaserScan, key: str) -> None:
        self._scan_counts[key] += 1
        if (self._scan_counts[key] % 10) != 1:
            return
        with self._lock:
            self.trackers[key].update_scan(msg.ranges)

    def _on_odom(self, msg: Odometry, key: str) -> None:
        t_abs = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y

        new_row = None
        with self._lock:
            if self._sim_t0 is None:
                self._sim_t0 = t_abs
            t_rel = max(0.0, t_abs - self._sim_t0)
            self._latest_sim_elapsed = max(self._latest_sim_elapsed, t_rel)
            new_row = self.trackers[key].update_odom(x, y, yaw, vx, vy, t_rel)
            if new_row is not None:
                self._lap_rows.append(new_row)
                self._rows_version += 1
                self._write_csv_locked(append_only=(len(self._lap_rows) > 1), row=new_row)

    def _format_csv_row(self, row: dict) -> list:
        return [
            row['car'],
            row['controller'],
            row['lap_number'],
            f"{row['lap_time_sec']:.3f}",
            f"{row['best_lap_sec']:.3f}",
            f"{row['avg_lap_sec']:.3f}",
            f"{row['delta_prev_sec']:+.3f}",
            f"{row['lap_distance_m']:.2f}",
            f"{row['peak_speed_mps']:.2f}",
            f"{row['min_clearance_m']:.3f}",
            f"{row['sim_time_sec']:.3f}",
        ]

    def _write_csv_locked(self, append_only: bool = False, row: dict = None) -> None:
        os.makedirs(os.path.dirname(self.csv_log_path) or '.', exist_ok=True)
        if append_only and row is not None and os.path.exists(self.csv_log_path):
            with open(self.csv_log_path, 'a', newline='') as f:
                csv.writer(f).writerow(self._format_csv_row(row))
            return
        with open(self.csv_log_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(CSV_HEADER)
            for r in self._lap_rows:
                writer.writerow(self._format_csv_row(r))

    def export_csv(self) -> int:
        """Write all recorded lap rows across all cars to `csv_log_path` and return row count."""
        with self._lock:
            self._write_csv_locked(append_only=False)
            return len(self._lap_rows)

    def get_snapshot(self) -> dict:
        """Return a consistent snapshot of all car cards and lap rows for the GUI thread."""
        with self._lock:
            return {
                'mode': self.mode,
                'map_name': self.map_name,
                'num_cars': self.num_cars,
                'sim_elapsed': self._latest_sim_elapsed,
                'cards': [self.trackers[k].snapshot() for k in self.car_order],
                'rows': list(self._lap_rows),
                'rows_version': self._rows_version,
            }


def _launch_monitor_gui(node: RaceMonitorNode, stop_event: threading.Event) -> None:
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title(f"F1Tenth_Multicar — Multi-Car Telemetry & Lap Monitor ({node.mode})")
    root.geometry('1180x760')
    root.resizable(True, True)
    root.minsize(640, 420)
    root.configure(bg='#0f172a')

    # ---- Header ----
    header = tk.Frame(root, bg='#1e293b', padx=16, pady=10)
    header.pack(fill='x', padx=12, pady=(10, 6))

    tk.Label(
        header,
        text='F1Tenth_Multicar — Live Multi-Car Telemetry & Lap-Wise Monitor',
        font=('DejaVu Sans', 13, 'bold'),
        fg='#f8fafc',
        bg='#1e293b',
    ).pack(side='left')

    right_hdr = tk.Frame(header, bg='#1e293b')
    right_hdr.pack(side='right')

    hdr_meta = tk.Label(
        right_hdr,
        text=f'Mode: {node.mode}  |  Map: {node.map_name}  |  Sim: 0.0 s',
        font=('DejaVu Sans Mono', 10, 'bold'),
        fg='#38bdf8',
        bg='#1e293b',
    )
    hdr_meta.pack(side='left', padx=(0, 12))

    save_status_lbl = tk.Label(right_hdr, text='', font=('DejaVu Sans Mono', 9), fg='#4ade80', bg='#1e293b')
    save_status_lbl.pack(side='left', padx=(0, 8))

    def _on_save_csv():
        count = node.export_csv()
        save_status_lbl.config(text=f'Saved {count} rows')
        root.after(2000, lambda: save_status_lbl.config(text=''))

    tk.Button(
        right_hdr,
        text='Save CSV',
        command=_on_save_csv,
        font=('DejaVu Sans', 9, 'bold'),
        bg='#0284c7',
        fg='#ffffff',
        activebackground='#0369a1',
        activeforeground='#ffffff',
        relief='flat',
        padx=12,
        pady=4,
        cursor='hand2',
    ).pack(side='left')

    # ---- Car Cards Panel ----
    cards_container = tk.Frame(root, bg='#0f172a')
    cards_container.pack(fill='x', padx=12, pady=4)
    cols_per_row = 2 if node.num_cars > 1 else 1
    for c in range(cols_per_row):
        cards_container.grid_columnconfigure(c, weight=1, uniform='carcard')

    card_widgets = {}
    for idx in range(node.num_cars):
        spec = CAR_SPECS[idx]
        r_idx, c_idx = divmod(idx, cols_per_row)
        card = tk.Frame(cards_container, bg='#1e293b', padx=14, pady=10, highlightthickness=1, highlightbackground='#334155')
        card.grid(row=r_idx, column=c_idx, sticky='nsew', padx=(0 if c_idx == 0 else 6, 0 if c_idx == cols_per_row - 1 else 6), pady=4)

        top_row = tk.Frame(card, bg='#1e293b')
        top_row.pack(fill='x')

        title_lbl = tk.Label(
            top_row,
            text=f"● {spec['label']}",
            font=('DejaVu Sans', 11, 'bold'),
            fg=spec['color'],
            bg='#1e293b',
        )
        title_lbl.pack(side='left')

        lap_badge = tk.Label(
            top_row,
            text=f'LAP 0/{node.target_laps}  |  WAITING',
            font=('DejaVu Sans Mono', 10, 'bold'),
            fg='#facc15',
            bg='#1e293b',
        )
        lap_badge.pack(side='right')

        spd_lbl = tk.Label(
            card,
            text='0.00 m/s  (0.0 km/h)',
            font=('DejaVu Sans Mono', 15, 'bold'),
            fg='#f8fafc',
            bg='#1e293b',
        )
        spd_lbl.pack(anchor='w', pady=(4, 4))

        bar_canvas = tk.Canvas(card, height=12, bg='#0f172a', highlightthickness=1, highlightbackground='#334155')
        bar_canvas.pack(fill='x', pady=(0, 5))
        bar_rect = bar_canvas.create_rectangle(0, 0, 0, 12, fill=spec['color'], width=0)

        metrics_lbl = tk.Label(
            card,
            text='Cur: 0.00s | Best: --.--s | Avg: --.--s | Dist: 0.0m | Clear: --.--m',
            font=('DejaVu Sans Mono', 9),
            fg='#cbd5e1',
            bg='#1e293b',
        )
        metrics_lbl.pack(anchor='w')

        card_widgets[spec['key']] = {
            'title': title_lbl,
            'lap': lap_badge,
            'speed': spd_lbl,
            'canvas': bar_canvas,
            'rect': bar_rect,
            'metrics': metrics_lbl,
            'color': spec['color'],
        }

    # ---- Lap-Wise Data Table Panel ----
    table_panel = tk.Frame(root, bg='#1e293b', padx=12, pady=10)
    table_panel.pack(fill='both', expand=True, padx=12, pady=(4, 12))

    filter_bar = tk.Frame(table_panel, bg='#1e293b')
    filter_bar.pack(fill='x', pady=(0, 8))

    tk.Label(
        filter_bar,
        text='LAP-BY-LAP RECORDS (ALL CARS)',
        font=('DejaVu Sans', 10, 'bold'),
        fg='#38bdf8',
        bg='#1e293b',
    ).pack(side='left', padx=(0, 14))

    state_ui = {'filter': 'all', 'shown_version': -1}
    filter_buttons = {}

    def _set_filter(new_key: str):
        state_ui['filter'] = new_key
        state_ui['shown_version'] = -1
        for k, btn in filter_buttons.items():
            btn.config(bg='#0284c7' if k == new_key else '#334155')

    btn_specs = [('all', 'All Cars')] + [(CAR_SPECS[i]['key'], CAR_SPECS[i]['label']) for i in range(node.num_cars)]
    if node.num_cars == 1:
        btn_specs = [('all', 'All Laps')]
    for k, lbl in btn_specs:
        b = tk.Button(
            filter_bar,
            text=lbl,
            command=lambda fk=k: _set_filter(fk),
            font=('DejaVu Sans', 9, 'bold'),
            bg='#0284c7' if k == 'all' else '#334155',
            fg='#f8fafc',
            activebackground='#0369a1',
            activeforeground='#ffffff',
            relief='flat',
            padx=10,
            pady=3,
            cursor='hand2',
        )
        b.pack(side='left', padx=3)
        filter_buttons[k] = b

    row_count_lbl = tk.Label(
        filter_bar,
        text=f'Recorded: 0  |  CSV: {node.csv_log_path}',
        font=('DejaVu Sans Mono', 9),
        fg='#94a3b8',
        bg='#1e293b',
    )
    row_count_lbl.pack(side='right')

    style = ttk.Style()
    style.theme_use('clam')
    style.configure(
        'Race.Treeview',
        background='#0f172a',
        foreground='#f8fafc',
        fieldbackground='#0f172a',
        rowheight=24,
        font=('DejaVu Sans Mono', 9),
    )
    style.configure(
        'Race.Treeview.Heading',
        background='#334155',
        foreground='#f8fafc',
        font=('DejaVu Sans', 9, 'bold'),
    )

    columns = ('car', 'lap', 'time', 'best', 'avg', 'delta', 'dist', 'peak', 'clear', 'sim_t')
    tree_wrap = tk.Frame(table_panel, bg='#1e293b')
    tree_wrap.pack(fill='both', expand=True)

    tree = ttk.Treeview(tree_wrap, columns=columns, show='headings', style='Race.Treeview')
    vsb = ttk.Scrollbar(tree_wrap, orient='vertical', command=tree.yview)
    tree.configure(yscrollcommand=vsb.set)
    vsb.pack(side='right', fill='y')
    tree.pack(side='left', fill='both', expand=True)

    col_cfg = {
        'car': ('Car', 90),
        'lap': ('Lap #', 65),
        'time': ('Time (s)', 95),
        'best': ('Best (s)', 95),
        'avg': ('Avg (s)', 95),
        'delta': ('Delta Prev', 95),
        'dist': ('Distance (m)', 105),
        'peak': ('Peak (m/s)', 95),
        'clear': ('Clear (m)', 95),
        'sim_t': ('Sim Time (s)', 105),
    }
    for cid, (heading, width) in col_cfg.items():
        tree.heading(cid, text=heading)
        tree.column(cid, width=width, minwidth=50, anchor='center', stretch=True)

    for spec in CAR_SPECS:
        tree.tag_configure(spec['key'], background=spec['bg_tag'], foreground=spec['color'])

    def _on_close():
        stop_event.set()
        root.destroy()

    root.protocol('WM_DELETE_WINDOW', _on_close)

    def _refresh():
        if stop_event.is_set():
            root.destroy()
            return

        snap = node.get_snapshot()
        hdr_meta.config(text=f"Mode: {snap['mode']}  |  Map: {snap['map_name']}  |  Sim: {snap['sim_elapsed']:6.1f} s")

        for c in snap['cards']:
            w = card_widgets[c['key']]
            w['title'].config(text=f"● {c['label']} ({c['controller']})")
            if c['status'] == 'RACING':
                lap_disp = f"LAP {min(c['completed_laps'] + 1, c['target_laps'])}/{c['target_laps']}"
            else:
                lap_disp = f"LAP {c['completed_laps']}/{c['target_laps']}"
            w['lap'].config(
                text=f"{lap_disp}  |  {c['status']}",
                fg='#4ade80' if c['status'] == 'RACING' else ('#38bdf8' if c['status'] == 'FINISHED' else '#facc15'),
            )
            spd = c['speed_mps']
            w['speed'].config(text=f"{spd:5.2f} m/s  ({spd * 3.6:4.1f} km/h)")

            cw = max(w['canvas'].winfo_width(), 200)
            max_ref = 16.5 if snap['mode'] == 'static_lidar' else 11.5
            fill_w = int(min(1.0, max(0.0, spd / max_ref)) * cw)
            w['canvas'].coords(w['rect'], 0, 0, fill_w, 12)

            best_s = f"{c['best_lap_time']:.2f}s" if c['best_lap_time'] is not None else '--.--s'
            avg_s = f"{c['avg_lap_time']:.2f}s" if c['avg_lap_time'] is not None else '--.--s'
            clr_s = f"{c['min_clear_lap']:.3f}m" if c['min_clear_lap'] is not None else '--.--m'
            w['metrics'].config(
                text=f"Cur: {c['current_lap_time']:5.1f}s | Best: {best_s} | Avg: {avg_s} | Dist: {c['lap_dist_m']:5.1f}m | Clear: {clr_s}"
            )

        if snap['rows_version'] != state_ui['shown_version']:
            state_ui['shown_version'] = snap['rows_version']
            filt = state_ui['filter']
            rows = [r for r in snap['rows'] if filt == 'all' or r['car_key'] == filt]
            for item in tree.get_children():
                tree.delete(item)
            last_iid = None
            for r in rows:
                star = ' ★' if r['is_best'] else ''
                last_iid = tree.insert(
                    '',
                    'end',
                    values=(
                        r['car'],
                        f"Lap {r['lap_number']:2d}",
                        f"{r['lap_time_sec']:.3f} s{star}",
                        f"{r['best_lap_sec']:.3f} s",
                        f"{r['avg_lap_sec']:.3f} s",
                        f"{r['delta_prev_sec']:+.3f} s",
                        f"{r['lap_distance_m']:.2f}",
                        f"{r['peak_speed_mps']:.2f}",
                        f"{r['min_clearance_m']:.3f}",
                        f"{r['sim_time_sec']:.2f}",
                    ),
                    tags=(r['car_key'],),
                )
            if last_iid is not None:
                tree.see(last_iid)
            row_count_lbl.config(text=f"Recorded: {len(snap['rows'])}  |  CSV: {node.csv_log_path}")

        root.after(100, _refresh)

    root.after(100, _refresh)
    root.mainloop()


def _launch_monitor_qt(node: RaceMonitorNode, stop_event: threading.Event) -> None:
    """PyQt5 fallback monitor window for ROS 2 Desktop systems lacking python3-tk or using Wayland."""
    from PyQt5.QtCore import Qt, QTimer
    from PyQt5.QtGui import QColor, QFont
    from PyQt5.QtWidgets import (
        QAbstractItemView,
        QApplication,
        QFrame,
        QGridLayout,
        QHBoxLayout,
        QHeaderView,
        QLabel,
        QProgressBar,
        QPushButton,
        QTableWidget,
        QTableWidgetItem,
        QVBoxLayout,
        QWidget,
    )

    class MonitorWindow(QWidget):
        def __init__(self):
            super().__init__()
            self.setWindowTitle(f"F1Tenth_Multicar — Multi-Car Telemetry & Lap Monitor ({node.mode})")
            self.resize(1180, 760)
            self.setMinimumSize(640, 420)
            self.setStyleSheet("QWidget { background-color: #0f172a; color: #f8fafc; }")

            root_layout = QVBoxLayout(self)
            root_layout.setContentsMargins(12, 10, 12, 12)
            root_layout.setSpacing(8)

            # ---- Header ----
            hdr = QFrame()
            hdr.setStyleSheet("QFrame { background-color: #1e293b; border-radius: 4px; }")
            hdr_lay = QHBoxLayout(hdr)
            hdr_lay.setContentsMargins(16, 10, 16, 10)

            title_lbl = QLabel('F1Tenth_Multicar — Live Multi-Car Telemetry & Lap-Wise Monitor')
            title_lbl.setFont(QFont('DejaVu Sans', 12, QFont.Bold))
            title_lbl.setStyleSheet("color: #f8fafc; background: transparent;")
            hdr_lay.addWidget(title_lbl)
            hdr_lay.addStretch()

            self.hdr_meta = QLabel(f"Mode: {node.mode}  |  Map: {node.map_name}  |  Sim: 0.0 s")
            self.hdr_meta.setFont(QFont('DejaVu Sans Mono', 10, QFont.Bold))
            self.hdr_meta.setStyleSheet("color: #38bdf8; background: transparent;")
            hdr_lay.addWidget(self.hdr_meta)

            self.save_status_lbl = QLabel('')
            self.save_status_lbl.setFont(QFont('DejaVu Sans Mono', 9))
            self.save_status_lbl.setStyleSheet("color: #4ade80; background: transparent; padding-left: 8px;")
            hdr_lay.addWidget(self.save_status_lbl)

            save_btn = QPushButton('Save CSV')
            save_btn.setFont(QFont('DejaVu Sans', 9, QFont.Bold))
            save_btn.setCursor(Qt.PointingHandCursor)
            save_btn.setStyleSheet(
                "QPushButton { background-color: #0284c7; color: #ffffff; border: none; border-radius: 3px; padding: 5px 12px; }"
                "QPushButton:hover { background-color: #0369a1; }"
            )
            save_btn.clicked.connect(self._on_save_csv)
            hdr_lay.addWidget(save_btn)
            root_layout.addWidget(hdr)

            # ---- Car Cards Panel ----
            cards_wrap = QWidget()
            cards_grid = QGridLayout(cards_wrap)
            cards_grid.setContentsMargins(0, 0, 0, 0)
            cards_grid.setSpacing(8)
            cols_per_row = 2 if node.num_cars > 1 else 1
            for c in range(cols_per_row):
                cards_grid.setColumnStretch(c, 1)

            self.card_widgets = {}
            for idx in range(node.num_cars):
                spec = CAR_SPECS[idx]
                r_idx, c_idx = divmod(idx, cols_per_row)
                card = QFrame()
                card.setStyleSheet("QFrame { background-color: #1e293b; border: 1px solid #334155; border-radius: 4px; }")
                clay = QVBoxLayout(card)
                clay.setContentsMargins(14, 10, 14, 10)
                clay.setSpacing(4)

                top_row = QHBoxLayout()
                c_title = QLabel(f"● {spec['label']}")
                c_title.setFont(QFont('DejaVu Sans', 11, QFont.Bold))
                c_title.setStyleSheet(f"color: {spec['color']}; border: none; background: transparent;")
                top_row.addWidget(c_title)
                top_row.addStretch()

                lap_badge = QLabel(f"LAP 0/{node.target_laps}  |  WAITING")
                lap_badge.setFont(QFont('DejaVu Sans Mono', 10, QFont.Bold))
                lap_badge.setStyleSheet("color: #facc15; border: none; background: transparent;")
                top_row.addWidget(lap_badge)
                clay.addLayout(top_row)

                spd_lbl = QLabel('0.00 m/s  (0.0 km/h)')
                spd_lbl.setFont(QFont('DejaVu Sans Mono', 14, QFont.Bold))
                spd_lbl.setStyleSheet("color: #f8fafc; border: none; background: transparent;")
                clay.addWidget(spd_lbl)

                bar = QProgressBar()
                bar.setRange(0, 1000)
                bar.setValue(0)
                bar.setTextVisible(False)
                bar.setFixedHeight(12)
                bar.setStyleSheet(
                    "QProgressBar { background-color: #0f172a; border: 1px solid #334155; border-radius: 2px; }"
                    f"QProgressBar::chunk {{ background-color: {spec['color']}; }}"
                )
                clay.addWidget(bar)

                metrics_lbl = QLabel('Cur: 0.00s | Best: --.--s | Avg: --.--s | Dist: 0.0m | Clear: --.--m')
                metrics_lbl.setFont(QFont('DejaVu Sans Mono', 9))
                metrics_lbl.setStyleSheet("color: #cbd5e1; border: none; background: transparent;")
                clay.addWidget(metrics_lbl)

                cards_grid.addWidget(card, r_idx, c_idx)
                self.card_widgets[spec['key']] = {
                    'title': c_title,
                    'lap': lap_badge,
                    'speed': spd_lbl,
                    'bar': bar,
                    'metrics': metrics_lbl,
                }
            root_layout.addWidget(cards_wrap)

            # ---- Lap-Wise Data Table Panel ----
            table_panel = QFrame()
            table_panel.setStyleSheet("QFrame { background-color: #1e293b; border-radius: 4px; }")
            tlay = QVBoxLayout(table_panel)
            tlay.setContentsMargins(12, 10, 12, 12)
            tlay.setSpacing(8)

            fbar = QHBoxLayout()
            tbl_hdr = QLabel('LAP-BY-LAP RECORDS (ALL CARS)')
            tbl_hdr.setFont(QFont('DejaVu Sans', 10, QFont.Bold))
            tbl_hdr.setStyleSheet("color: #38bdf8; background: transparent;")
            fbar.addWidget(tbl_hdr)

            self.filter_key = 'all'
            self.shown_version = -1
            self.filter_buttons = {}
            btn_specs = [('all', 'All Cars')] + [(CAR_SPECS[i]['key'], CAR_SPECS[i]['label']) for i in range(node.num_cars)]
            if node.num_cars == 1:
                btn_specs = [('all', 'All Laps')]
            for fk, lbl in btn_specs:
                b = QPushButton(lbl)
                b.setFont(QFont('DejaVu Sans', 9, QFont.Bold))
                b.setCursor(Qt.PointingHandCursor)
                b.clicked.connect(lambda _chk=False, k=fk: self._set_filter(k))
                fbar.addWidget(b)
                self.filter_buttons[fk] = b
            self._style_filter_buttons()

            fbar.addStretch()
            self.row_count_lbl = QLabel(f"Recorded: 0  |  CSV: {node.csv_log_path}")
            self.row_count_lbl.setFont(QFont('DejaVu Sans Mono', 9))
            self.row_count_lbl.setStyleSheet("color: #94a3b8; background: transparent;")
            fbar.addWidget(self.row_count_lbl)
            tlay.addLayout(fbar)

            headers = ['Car', 'Lap #', 'Time (s)', 'Best (s)', 'Avg (s)', 'Delta Prev', 'Distance (m)', 'Peak (m/s)', 'Clear (m)', 'Sim Time (s)']
            self.table = QTableWidget(0, len(headers))
            self.table.setHorizontalHeaderLabels(headers)
            self.table.verticalHeader().setVisible(False)
            self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
            self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
            self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
            self.table.setStyleSheet(
                "QTableWidget { background-color: #0f172a; color: #f8fafc; gridline-color: #1e293b; border: none; }"
                "QHeaderView::section { background-color: #334155; color: #f8fafc; font-weight: bold; padding: 4px; border: none; }"
            )
            self.table.setFont(QFont('DejaVu Sans Mono', 9))
            tlay.addWidget(self.table)
            root_layout.addWidget(table_panel, stretch=1)

            self.timer = QTimer(self)
            self.timer.timeout.connect(self._refresh)
            self.timer.start(100)

        def _style_filter_buttons(self):
            for k, btn in self.filter_buttons.items():
                bg = '#0284c7' if k == self.filter_key else '#334155'
                btn.setStyleSheet(
                    f"QPushButton {{ background-color: {bg}; color: #f8fafc; border: none; border-radius: 3px; padding: 4px 10px; }}"
                    "QPushButton:hover { background-color: #0369a1; }"
                )

        def _set_filter(self, new_key: str):
            self.filter_key = new_key
            self.shown_version = -1
            self._style_filter_buttons()

        def _on_save_csv(self):
            count = node.export_csv()
            self.save_status_lbl.setText(f"Saved {count} rows")
            QTimer.singleShot(2000, lambda: self.save_status_lbl.setText(''))

        def closeEvent(self, event):
            stop_event.set()
            event.accept()

        def _refresh(self):
            if stop_event.is_set():
                self.close()
                return

            snap = node.get_snapshot()
            self.hdr_meta.setText(f"Mode: {snap['mode']}  |  Map: {snap['map_name']}  |  Sim: {snap['sim_elapsed']:6.1f} s")

            for c in snap['cards']:
                w = self.card_widgets[c['key']]
                w['title'].setText(f"● {c['label']} ({c['controller']})")
                if c['status'] == 'RACING':
                    lap_disp = f"LAP {min(c['completed_laps'] + 1, c['target_laps'])}/{c['target_laps']}"
                else:
                    lap_disp = f"LAP {c['completed_laps']}/{c['target_laps']}"
                badge_color = '#4ade80' if c['status'] == 'RACING' else ('#38bdf8' if c['status'] == 'FINISHED' else '#facc15')
                w['lap'].setText(f"{lap_disp}  |  {c['status']}")
                w['lap'].setStyleSheet(f"color: {badge_color}; border: none; background: transparent;")

                spd = c['speed_mps']
                w['speed'].setText(f"{spd:5.2f} m/s  ({spd * 3.6:4.1f} km/h)")
                max_ref = 16.5 if snap['mode'] == 'static_lidar' else 11.5
                w['bar'].setValue(int(min(1.0, max(0.0, spd / max_ref)) * 1000))

                best_s = f"{c['best_lap_time']:.2f}s" if c['best_lap_time'] is not None else '--.--s'
                avg_s = f"{c['avg_lap_time']:.2f}s" if c['avg_lap_time'] is not None else '--.--s'
                clr_s = f"{c['min_clear_lap']:.3f}m" if c['min_clear_lap'] is not None else '--.--m'
                w['metrics'].setText(
                    f"Cur: {c['current_lap_time']:5.1f}s | Best: {best_s} | Avg: {avg_s} | Dist: {c['lap_dist_m']:5.1f}m | Clear: {clr_s}"
                )

            if snap['rows_version'] != self.shown_version:
                self.shown_version = snap['rows_version']
                filt = self.filter_key
                rows = [r for r in snap['rows'] if filt == 'all' or r['car_key'] == filt]
                tag_map = {s['key']: (QColor(s['bg_tag']), QColor(s['color'])) for s in CAR_SPECS}
                self.table.setRowCount(len(rows))
                for row_idx, r in enumerate(rows):
                    star = ' ★' if r['is_best'] else ''
                    vals = (
                        r['car'],
                        f"Lap {r['lap_number']:2d}",
                        f"{r['lap_time_sec']:.3f} s{star}",
                        f"{r['best_lap_sec']:.3f} s",
                        f"{r['avg_lap_sec']:.3f} s",
                        f"{r['delta_prev_sec']:+.3f} s",
                        f"{r['lap_distance_m']:.2f}",
                        f"{r['peak_speed_mps']:.2f}",
                        f"{r['min_clearance_m']:.3f}",
                        f"{r['sim_time_sec']:.2f}",
                    )
                    bg_c, fg_c = tag_map.get(r['car_key'], (QColor('#0f172a'), QColor('#f8fafc')))
                    for col_idx, txt in enumerate(vals):
                        item = QTableWidgetItem(txt)
                        item.setTextAlignment(Qt.AlignCenter)
                        item.setBackground(bg_c)
                        item.setForeground(fg_c)
                        self.table.setItem(row_idx, col_idx, item)
                if rows:
                    self.table.scrollToBottom()
                self.row_count_lbl.setText(f"Recorded: {len(snap['rows'])}  |  CSV: {node.csv_log_path}")

    app = QApplication.instance() or QApplication(sys.argv[:1])
    win = MonitorWindow()
    win.show()
    app.exec_()


def main(args=None):
    rclpy.init(args=args)
    node = RaceMonitorNode()
    stop_event = threading.Event()

    def _sigint_handler(_sig, _frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _sigint_handler)

    def _spin_worker():
        try:
            while rclpy.ok() and not stop_event.is_set():
                rclpy.spin_once(node, timeout_sec=0.05)
        except Exception:
            pass

    spin_thread = threading.Thread(target=_spin_worker, daemon=True)
    spin_thread.start()

    try:
        has_x11 = bool(os.environ.get('DISPLAY') or os.name == 'nt')
        has_wayland = bool(os.environ.get('WAYLAND_DISPLAY'))
        backend = os.environ.get('RACE_MONITOR_BACKEND', '').strip().lower()

        if has_x11 or has_wayland:
            launched = False
            if backend != 'qt' and has_x11:
                try:
                    _launch_monitor_gui(node, stop_event)
                    launched = True
                except Exception as exc:
                    if backend == 'tk':
                        print(f"[race_monitor_node] Tkinter monitor failed: {exc}", file=sys.stderr, flush=True)
                    else:
                        print(
                            f"[race_monitor_node] Tkinter unavailable ({exc}); switching to PyQt5 monitor window.",
                            file=sys.stderr,
                            flush=True,
                        )
            if (not launched) and (not stop_event.is_set()):
                try:
                    _launch_monitor_qt(node, stop_event)
                    launched = True
                except Exception as exc:
                    print(
                        f"[race_monitor_node] GUI monitor disabled ({exc}); continuing headless CSV logging.",
                        file=sys.stderr,
                        flush=True,
                    )
            if not launched:
                while rclpy.ok() and not stop_event.is_set():
                    time.sleep(0.1)
        else:
            while rclpy.ok() and not stop_event.is_set():
                time.sleep(0.1)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        stop_event.set()
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
        spin_thread.join(timeout=1.0)


if __name__ == '__main__':
    main()
