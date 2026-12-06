# 🏎️ F1Tenth_Multicar — 4-Car Reactive LiDAR Racing & Dynamic Overtaking Suite (`Sakhir_map_edited_01`)

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE_%7C_FOXY_%7C_JAZZY-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)
![Python 3.10](https://img.shields.io/badge/PYTHON-3.10_VERIFIED-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)
![4-Car Lockstep](https://img.shields.io/badge/MULTI--AGENT-4_URDF_CARS_LOCKSTEP-059669?style=for-the-badge&labelColor=1e293b)
![Zero Collisions](https://img.shields.io/badge/10--LAP_VALIDATION-0_COLLISIONS-16a34a?style=for-the-badge&labelColor=1e293b)
![9 Clean Overtakes](https://img.shields.io/badge/4--CAR_DYNAMIC-9_CLEAN_OVERTAKES-ea580c?style=for-the-badge&labelColor=1e293b)
![Zero-Config Setup](https://img.shields.io/badge/INSTALL-1--COMMAND_OR_MANUAL-0284c7?style=for-the-badge&labelColor=1e293b)

- **Repository**: [`https://github.com/Bishal-yeti/F1Tenth_Multicar`](https://github.com/Bishal-yeti/F1Tenth_Multicar)
- **Author**: Bishal (`Bishal-yeti`)
- **Course**: Autonomous Vehicles — F1Tenth Static & Dynamic Multi-Car Competition
- **Competition Map**: **Unmodified Edited Sakhir GP (`Sakhir_map_edited_01`)** *(+ 12 additional F1Tenth circuits bundled via `./scripts/switch_map.sh`)*
- **Key Docs**: [**`docs/FINAL_PROJECT.md`**](docs/FINAL_PROJECT.md) *(Full Technical Report & Oral Defense)* · [**`HANDOVER.md`**](HANDOVER.md) *(Fresh-PC Setup Guide)* · [**`rosbags/README.md`**](rosbags/README.md) *(Rosbag Record/Replay Guide)*

---

## 🗺️ 1. Edited Competition Map (`Sakhir_map_edited_01`) & 4-Car Starting Grid

Every user-drawn static obstacle, narrow inner V-hairpin, wavy line, and marker dot on [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) (`2000×2000`, `0.05695 m/px`, origin `[-26.16613846019197, -46.60161969973893, 0.0]`) is preserved **100% unmodified**:

<p align="center">
  <img src="docs/sakhir_edited_map_overview.png" width="96%" alt="Edited Sakhir Map and 4-Car Starting Formation" />
  <br />
  <em>Left: Full unmodified <code>Sakhir_map_edited_01</code> circuit. Right: Zoomed 4-car starting formation at <code>5.0 m</code> spacing (Main Ego car at rear, 3 opponent URDF robots ahead, shifted <code>+0.65 m</code> laterally off the wavy line into the clear lane).</em>
</p>

<details>
<summary><strong>🖼️ Click to view raw unmodified map image (<code>src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png</code>)</strong></summary>
<p align="center">
  <img src="src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png" width="70%" alt="Raw Sakhir_map_edited_01.png" />
</p>
</details>

### 4-Car Formation & Controllers (`stheta = -2.635 rad`)

| Vehicle | Color (URDF) | Starting Pose `(x, y, θ)` | Spacing | Controller Node | Role & Tuning |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **Main Car (`ego_racecar`)** | Blue | `(31.0954, -23.2884, -2.635)` | Rear (`0 m`) | `main_overtake_node` ([`main_overtake_core.py`](src/controllers/controllers/main_overtake_core.py)) | **F3 Reactive Overtaker**: `135°` FOV, `cw=0.36 m`, `bubble=0.44 m`, `side_guard=0.48 m`, `11.0 / 3.2 m/s` |
| **Opponent 1 (`opp_racecar`)** | Orange | `(26.7234, -25.7144, -2.635)` | `+5.0 m` | `opp_lidar_1` (`lidar_race_node`) | Pure-LiDAR `RealLidarRaceCore` (`4.6 / 2.5 m/s`, `side_guard=True`) |
| **Opponent 2 (`opp_racecar2`)** | Green | `(22.3514, -28.1404, -2.635)` | `+10.0 m` | `opp_lidar_2` (`lidar_race_node`) | Pure-LiDAR `RealLidarRaceCore` (`4.6 / 2.5 m/s`, `side_guard=True`) |
| **Opponent 3 (`opp_racecar3`)** | Purple | `(17.9794, -30.5664, -2.635)` | `+15.0 m` | `opp_lidar_3` (`lidar_race_node`) | Pure-LiDAR `RealLidarRaceCore` (`4.6 / 2.5 m/s`, `side_guard=True`) |

> All 4 cars use authentic default-scale F1Tenth URDF geometry (`0.58 m × 0.31 m` footprint, `0.3302 m` wheelbase) and drive **100% from real-time 2D LiDAR scans** (`1080` beams, `270°` FOV) with zero map oracle or inter-agent communication.

---

## 🏆 2. Verified 10-Lap Results & Live 4-Car Demo

<p align="center">
  <img src="docs/multicar_dynamic_preview.gif" width="90%" alt="4-Car Dynamic Overtaking Preview" />
  <br />
  <em>4-Car Dynamic Challenge preview on <code>Sakhir_map_edited_01</code> — true-to-scale <code>0.58 m × 0.31 m</code> 4-wheel F1Tenth cars + <code>12 m × 12 m</code> 1:1 Ego Follow-Cam inset.</em>
</p>

<p align="center">
  <img src="docs/multicar_results_overview.png" width="96%" alt="Verified 10-Lap Live ROS 2 Results and Trajectory" />
  <br />
  <em>Left: Live ROS 2 10-lap times comparing Challenge 1 (Static) vs. Challenge 2 (4-Car Dynamic). Right: Lap 1 Ego speed-colored racing line with verified clean overtake locations (Opp 1 @ 10.7 s, Opp 2 @ 32.6 s, Opp 3 @ 73.1 s).</em>
</p>

### Summary Table (Headless RK4 & Live ROS 2 Lockstep)

| Challenge | Environment | Laps | Collisions | Best Lap | Mean Lap | Total Time | Min Clearance | Verified Data & Video |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **1. Static Obstacles** | Headless RK4 (`MainOvertakeCore`) | `10 / 10` | `0` | `65.110 s` *(Lap 7)* | `65.200 s` | `652.0 s` | `0.259 m` | [`challenge1_static_laps.csv`](data/final_project/challenge1_static_laps.csv), [`static.pkl`](data/final_project/static.pkl) |
| **1. Static Obstacles** | **Live ROS 2** (`main_overtake_node`) | `10 / 10` | **`0`** | **`64.320 s`** *(Lap 1)* | `65.095 s` | `650.950 s` | `0.251 m` | [`ros_challenge1_static_laps.csv`](data/final_project/ros_challenge1_static_laps.csv), [`f1tenth_run_01`](rosbags/final_project/f1tenth_run_01/), [`final_project_challenge1_static.mp4`](videos/final_project_challenge1_static.mp4) |
| **2. Dynamic (4 Cars @ 5 m)** | Headless RK4 (`MainOvertakeCore` + `3× Opp`) | `10 / 10` | **`0` (all 4 cars)** | `65.050 s` *(Lap 6)* | `69.302 s` | `693.0 s` | `0.257 m` | [`challenge2_dynamic_laps.csv`](data/final_project/challenge2_dynamic_laps.csv), [`dynamic.pkl`](data/final_project/dynamic.pkl), **`9` overtakes** |
| **2. Dynamic (4 Cars @ 5 m)** | **Live ROS 2** (`main_overtake_node` + `3× lidar_race_node`) | `10 / 10` | **`0` (all 4 cars)** | **`65.080 s`** *(Lap 6)* | `69.026 s` | `690.260 s` | `0.243 m` | [`ros_challenge2_dynamic_laps.csv`](data/final_project/ros_challenge2_dynamic_laps.csv), [`f1tenth_run_02`](rosbags/final_project/f1tenth_run_02/), [`final_project_challenge2_dynamic.mp4`](videos/final_project_challenge2_dynamic.mp4) |

- 🎬 **Full Rendered 10-Lap Evidence MP4s (`1280×720` H.264, 1:1 scale)**:
  - Challenge 1 (Static Obstacles): [`videos/final_project_challenge1_static.mp4`](videos/final_project_challenge1_static.mp4) (`3.6M`, `130.40 s`)
  - Challenge 2 (4-Car Dynamic Overtaking): [`videos/final_project_challenge2_dynamic.mp4`](videos/final_project_challenge2_dynamic.mp4) (`4.7M`, `138.65 s`)
- 📦 **Recorded 10-Lap Live ROS 2 Rosbags (Included Directly in Repo, `zstd` `< 21 MB/split`)**:
  - Challenge 1: [`rosbags/final_project/f1tenth_run_01/`](rosbags/final_project/f1tenth_run_01/) (`253.5 MiB`, `13` splits, `662.90 s`, `496,044` msgs)
  - Challenge 2: [`rosbags/final_project/f1tenth_run_02/`](rosbags/final_project/f1tenth_run_02/) (`312.9 MiB`, `23` splits, `857.63 s`, `1,728,087` msgs, `69,115` synchronized packets/car) — see [`rosbags/README.md`](rosbags/README.md) to inspect & replay.
- 📘 **Full Lap-by-Lap Tables & Oral Defense Q&A**: [`docs/FINAL_PROJECT.md`](docs/FINAL_PROJECT.md).

---

## ⌨️ 3. Complete Manual Execution Guide (All Commands in Order)

### Step 1 — Clone & Build the Workspace
```bash
git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git
cd F1Tenth_Multicar

# Automated 1-command install + build + smoke test (recommended on fresh Ubuntu 22.04 / WSL2):
./setup_f1tenth.sh

# OR manual build if ROS 2 Humble & f1tenth_gym are already installed:
source /opt/ros/humble/setup.bash
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash
```

> **WSL2 / Mesa Users**: To prevent black map textures in RViz2, export software rasterization before launching manually (handled automatically by `./run_race.sh` and `challenge_launch.py`):
> ```bash
> export LIBGL_ALWAYS_SOFTWARE=1
> export GALLIUM_DRIVER=llvmpipe
> ```

---

### Step 2 — Run Challenge 2 (4-Car Dynamic Overtaking) & Challenge 1 (Static Obstacles)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash

# ── Challenge 2: 4-Car Dynamic Overtaking (1 Ego rear + 3 Opponents @ 5m, RViz2 + GUI) ──
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic opp_max_speed:=4.6 opp_min_speed:=2.5
# Shortcut:
./run_race.sh dynamic

# ── Challenge 1: Static Obstacles (1 Ego car on Sakhir_map_edited_01, RViz2 + GUI) ──
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static
# Shortcut:
./run_race.sh static

# ── Headless Launch (No RViz2 / No GUI window) ──
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic gui:=false
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static  gui:=false
```

---

### Step 3 — Manual Two-Terminal Launch (Simulator & Controller Separately)
```bash
# ── TERMINAL 1: Simulator + Map Server + RViz2 ──
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py num_agent:=1

# ── TERMINAL 2: Autonomous Controller Node ──
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run controllers main_overtake_node   # Main F3 Overtaking Controller
# Or alternative controllers:
ros2 run controllers lidar_race_node      # Adaptive LiDAR AI (used by opponents)
ros2 run controllers qualifier_node       # Fast-Start Qualifier AI
ros2 run controllers gap_node             # Constant-Trim Endurance AI
```

---

### Step 4 — Record, Inspect & Replay ROS 2 Rosbags
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash && source install/setup.bash

# ── Option A: Automated 10-lap run + zstd rosbag recording (stops cleanly after Lap 10) ──
./scripts/run_challenge.sh static  rosbags/final_project/f1tenth_run_01 true
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
# (Pass 'false' as the 3rd argument for faster headless recording)

# ── Option B: Manual ros2 bag record in Terminal 2 while challenge_launch.py runs ──
mkdir -p rosbags/final_project
ros2 bag record -a -o rosbags/final_project/f1tenth_run_02 \
  --compression-mode file --compression-format zstd --max-bag-size 45000000
# Press Ctrl+C once Lap 10 completes

# ── Inspect & Replay a Recorded Rosbag ──
ros2 bag info rosbags/final_project/f1tenth_run_02
ros2 bag play rosbags/final_project/f1tenth_run_02 --rate 0.5

# ── Visual Replay in RViz2 (Terminal 1: RViz2, Terminal 2: ros2 bag play) ──
rviz2 -d src/f1tenth_gym_ros/launch/gym_bridge.rviz
```

---

### Step 5 — Monitor Live ROS 2 Topics & View Saved CSVs
```bash
source /opt/ros/humble/setup.bash && source install/setup.bash

# Inspect active nodes & topics
ros2 node list
ros2 topic list

# Live telemetry streams (run in a second terminal while racing)
ros2 topic echo /lap_count
ros2 topic echo /lap_time
ros2 topic echo /best_lap_time
ros2 topic echo /race_telemetry
ros2 topic echo /drive
ros2 topic echo /opp_drive

# View verified 10-lap CSV tables
column -t -s, data/final_project/ros_challenge1_static_laps.csv
column -t -s, data/final_project/ros_challenge2_dynamic_laps.csv
```

---

### Step 6 — Headless Verification & 1:1 Scale MP4 Video Rendering
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash && source install/setup.bash

# Headless 10-lap RK4 physics verification + CSV & trajectory .pkl export
python3 scripts/competition_sim.py --mode static  --laps 10 \
  --csv data/final_project/challenge1_static_laps.csv --log data/final_project/static.pkl

python3 scripts/competition_sim.py --mode dynamic --laps 10 --num-opp 3 \
  --csv data/final_project/challenge2_dynamic_laps.csv --log data/final_project/dynamic.pkl

# Render 1280x720 H.264 MP4 videos (0.58m x 0.31m true-scale cars + 12m x 12m Follow-Cam)
python3 scripts/render_video.py data/final_project/static.pkl  videos/final_project_challenge1_static.mp4
python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4
```

---

### Step 7 — Switch Circuits (13 Bundled Maps)
```bash
./scripts/switch_map.sh                       # Interactive 13-map selector
./scripts/switch_map.sh Sakhir_map_edited_01  # Final Project Edited Sakhir (Default)
./scripts/switch_map.sh Sakhir_map            # Clean Sakhir GP
./scripts/switch_map.sh Zandvoort_map         # Example: switch & run ./run_race.sh race
```

---

## 📂 4. Repository Structure (Verified Files — This Project Only)

```text
F1Tenth_Multicar/
├── README.md                                # Project overview, edited map, results & manual commands
├── HANDOVER.md                              # Fresh-PC installation & execution handover guide
├── setup_f1tenth.sh                         # 1-command automated installer, builder & live RK4 smoke tester
├── run_race.sh                              # Interactive launcher (dynamic / static / race / sim / overtake / lidar / map / bench / guide)
├── data/final_project/                      # Verified Challenge 1 & Challenge 2 10-lap CSVs & .pkl trajectory logs
│   ├── challenge1_static_laps.csv           # Headless Challenge 1 10-lap CSV (best: 65.110 s, 0 col)
│   ├── challenge2_dynamic_laps.csv          # Headless Challenge 2 4-car 10-lap CSV (9 overtakes, 0 col)
│   ├── ros_challenge1_static_laps.csv       # Live ROS 2 Challenge 1 10-lap CSV (best: 64.369 s, 0 col)
│   ├── ros_challenge2_dynamic_laps.csv      # Live ROS 2 Challenge 2 4-car 10-lap CSV (best: 65.080 s, 0 col)
│   ├── ros_challenge1_gains.csv             # Live ROS 2 Challenge 1 lap-delta log
│   ├── ros_challenge2_gains.csv             # Live ROS 2 Challenge 2 lap-delta log
│   ├── static.pkl                           # 10-lap trajectory archive for render_video.py (Challenge 1)
│   └── dynamic.pkl                          # 4-car 10-lap trajectory archive for render_video.py (Challenge 2)
├── docs/
│   ├── FINAL_PROJECT.md                     # Complete technical report, lap tables & Oral Defense Q&A
│   ├── sakhir_edited_map_overview.png       # Edited Sakhir map + zoomed 4-car starting grid figure
│   ├── multicar_results_overview.png        # 10-lap Live ROS 2 comparison + Lap 1 overtake trajectory figure
│   └── multicar_dynamic_preview.gif         # Inline 4-car dynamic overtaking preview animation
├── rosbags/
│   ├── README.md                            # Complete rosbag record, inspect, replay & RViz2 playback procedure
│   └── final_project/
│       ├── f1tenth_run_01/                  # Challenge 1 10-lap live ROS 2 zstd rosbag (13 splits, 253.5 MiB)
│       └── f1tenth_run_02/                  # Challenge 2 4-car 10-lap live ROS 2 zstd rosbag (23 splits, 312.9 MiB)
├── scripts/
│   ├── run_challenge.sh                     # End-to-end live ROS 2 challenge launcher + zstd rosbag recorder
│   ├── competition_sim.py                   # Headless RK4 verifier with unwrapped centerline overtake counter
│   ├── render_video.py                      # True-to-scale 0.58 x 0.31 m 4-wheel MP4 renderer + 12 x 12 m Follow-Cam
│   └── switch_map.sh                        # Portable 13-map switcher & auto-rebuilder
├── videos/
│   ├── final_project_challenge1_static.mp4  # Challenge 1 10-lap evidence video (3.6M, 130.40 s)
│   └── final_project_challenge2_dynamic.mp4 # Challenge 2 4-car 10-lap evidence video (4.7M, 138.65 s)
└── src/
    ├── controllers/controllers/
    │   ├── main_overtake_core.py            # Main Ego Car F3 Follow-the-Gap + Side-Wall Guard core
    │   ├── main_overtake_node.py            # Main Ego Car ROS 2 node + Lap Counter + GUI + RViz HUD + CSV logger
    │   ├── lidar_race_core.py               # Opponent robot & Adaptive LiDAR core + Straightaway DRS
    │   ├── lidar_race_node.py               # Parameterized ROS 2 opponent node (/opp_scan{,2,3})
    │   ├── ftg_core.py                      # Core 7-stage Follow-the-Gap & Disparity Extender engine
    │   ├── telemetry_gui.py                 # Live Tkinter Speedometer & Lap-Time GUI window
    │   └── qualifier_{core,node}.py, gap_node.py  # Additional single-car controllers
    ├── f1tenth_gym_ros/
    │   ├── config/sim.yaml                  # Portable map_path ('Sakhir_map_edited_01'), num_agent: 4 & 4-car spawns
    │   ├── f1tenth_gym_ros/gym_bridge.py    # 1–4 agent lockstep RK4 bridge (sync barrier + odoms-before-scans + 300 ms watchdog)
    │   ├── launch/challenge_launch.py       # Unified Challenge 1 (static) & Challenge 2 (4-car dynamic) launcher
    │   ├── launch/race_launch.py            # Single-car all-in-one launcher (defaults to num_agent:=1 across all 13 maps)
    │   ├── launch/gym_bridge_launch.py      # Standalone simulator launcher (defaults to num_agent:=1; supports num_agent:=4)
    │   ├── launch/gym_bridge.rviz           # RViz2 layout with 4 URDF RobotModels (Transient Local QoS) + HUD
    │   ├── launch/{ego,opp,opp2,opp3}_racecar.xacro  # Authentic default-scale URDF racecars (Blue, Orange, Green, Purple)
    │   └── maps/                            # Sakhir_map_edited_01 + 12 official F1Tenth circuits (26 files)
    └── path_planning/                       # Waypoint utilities
```

---

## 🏗️ 5. 4-Car Reactive Architecture & Lockstep ROS 2 Bridge

```mermaid
flowchart TB
    subgraph SIM["F1Tenth Multi-Agent Simulation (f1tenth_gym_ros)"]
        GYM["f1tenth_gym Physics Engine\n(1–4 Agents, 100 Hz RK4 + Pacejka Tires + 1080-Beam LiDAR)"]
        BRIDGE["gym_bridge Node\n(Startup Sync Barrier + Lockstep Tick\n+ odoms-before-scans + 300 ms Watchdog)"]
        MAP["nav2_map_server\n(Sakhir_map_edited_01)"]
        RVIZ["RViz2 GUI\n(4 Default-Scale URDF RobotModels,\nTransient Local QoS + 3D HUD)"]
        GYM <--> BRIDGE
        MAP -->|"/map"| RVIZ
    end

    subgraph CTRL["Pure-LiDAR Autonomous Controllers (controllers)"]
        EGO["main_overtake_node (Blue, Rear)\nMainOvertakeCore F3 (11.0 / 3.2 m/s)"]
        OPPS["opp_lidar_1, 2, 3 (Orange, Green, Purple)\nlidar_race_node (4.6 / 2.5 m/s, side_guard)"]
        GUI["RaceTelemetryGUI (10 Hz Tkinter)\n& CSV Logger (data/final_project/)"]
        EGO --> GUI
    end

    BRIDGE -->|"/scan, /ego_racecar/odom"| EGO
    BRIDGE -->|"/opp_scan{,2,3}, /opp_racecar{,2,3}/odom"| OPPS
    EGO -->|"/drive (Ackermann)"| BRIDGE
    OPPS -->|"/opp_drive{,2,3} (Ackermann)"| BRIDGE
    EGO -->|"/lap_hud_markers, /lap_count, /lap_time"| RVIZ
```

### Key Engineering Fixes Built Into `F1Tenth_Multicar`
1. **Deterministic 4-Car Lockstep (`gym_bridge.py`)**: Waits for all 4 controller subscriptions at startup (zero startup skew), uses `qos=1` drive queues, publishes all `odoms` before `scans`, and steps physics only once all 4 drive commands arrive (with a `300 ms` watchdog).
2. **Callback Ordering (`main_overtake_node.py` & `lidar_race_node.py`)**: Registers `odom_sub` before `scan_sub` so every controller always reads its current velocity on the exact tick of its `LaserScan`.
3. **Authentic Default-Scale URDF Models (`gym_bridge.rviz`)**: All 4 `RobotModel` displays use `Durability Policy: Transient Local` so Blue, Orange, Green, and Purple `0.58 m × 0.31 m` URDF racecars render reliably even if RViz2 finishes loading after `robot_state_publisher`.

---

## 🛠️ 6. Complete Manual Installation From Scratch (Fresh Ubuntu 22.04 / WSL2)

If you prefer manual installation instead of `./setup_f1tenth.sh` (see [`HANDOVER.md`](HANDOVER.md) for full troubleshooting):

```bash
# 1. Install ROS 2 Humble Desktop (Ubuntu 22.04)
sudo apt update && sudo apt install -y locales software-properties-common curl gnupg lsb-release build-essential git
sudo locale-gen en_US en_US.UTF-8 && sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository universe -y && sudo apt update
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update && sudo apt install -y ros-humble-desktop

# 2. Install ROS 2 Simulation, RViz2, Rosbag Compression & Media Packages
sudo apt install -y \
  ros-humble-rviz2 ros-humble-ackermann-msgs ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-teleop-twist-keyboard ros-humble-tf-transformations ros-humble-rosbag2-compression-zstd \
  python3-colcon-common-extensions python3-rosdep python3-pip python3-tk ffmpeg

# 3. Install Verified Python Stack & f1tenth_gym
python3 -m pip install --upgrade "pip<24.1" "setuptools==58.2.0" "wheel<0.40.0"
python3 -m pip install \
  "gym==0.19.0" "numpy==1.22.0" "scipy>=1.7.3,<1.12.0" "numba>=0.55.2" \
  "Pillow>=9.0.1" "PyYAML>=5.3.1" "pyglet<1.5" "pyopengl" \
  "transforms3d>=0.4.1" "shapely>=1.8.5" "matplotlib>=3.5.0,<3.9.0"
git clone https://github.com/f1tenth/f1tenth_gym.git ~/f1tenth_gym
(cd ~/f1tenth_gym && python3 -m pip install -e . --no-build-isolation --no-deps)

# 4. Clone & Build F1Tenth_Multicar
git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git ~/F1Tenth_Multicar
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
sudo apt purge -y python3-coverage || true
python3 -m pip uninstall -y coverage || true
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash
```
