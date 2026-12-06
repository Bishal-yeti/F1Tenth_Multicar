# 🏎️ F1Tenth_Multicar — 4-Car Reactive LiDAR Racing, Overtaking & Zero-Config ROS 2 Suite

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE_%7C_FOXY_%7C_JAZZY-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)
![Python 3.10+](https://img.shields.io/badge/PYTHON-3.8--3.12-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)
![4-Car Lockstep Multi-Agent](https://img.shields.io/badge/MULTI--AGENT-4_URDF_CARS_LOCKSTEP-059669?style=for-the-badge&labelColor=1e293b)
![13 Bundled Tracks](https://img.shields.io/badge/TRACKS_BUNDLED-13_CIRCUIT_MAPS-7c3aed?style=for-the-badge&labelColor=1e293b)
![Validation 10 Collision-Free Laps](https://img.shields.io/badge/VALIDATION-10_COLLISION--FREE_LAPS-16a34a?style=for-the-badge&labelColor=1e293b)
![Zero-Config Setup](https://img.shields.io/badge/SETUP-1--COMMAND_AUTO_INSTALL-0284c7?style=for-the-badge&labelColor=1e293b)
[![Watch on YouTube](https://img.shields.io/badge/YOUTUBE-WATCH_DEMO_VIDEO-dc2626?style=for-the-badge&logo=youtube&logoColor=white&labelColor=1e293b)](https://www.youtube.com/watch?v=ZLSqsSyalms)

- **Repository**: [`https://github.com/Bishal-yeti/F1Tenth_Multicar`](https://github.com/Bishal-yeti/F1Tenth_Multicar)
- **Author**: Bishal (`Bishal-yeti`)
- **Course**: Autonomous Vehicles — F1Tenth Autonomous Racing & Multi-Car Competition
- **Primary Competition Maps**: **Edited Sakhir GP (`Sakhir_map_edited_01`, default)** & **Official Sakhir GP (`Sakhir_map`)** *(+ 11 more official F1Tenth circuits = **13 bundled tracks**, switchable in 1 command)*
- **YouTube Baseline Demo**: [https://www.youtube.com/watch?v=ZLSqsSyalms](https://www.youtube.com/watch?v=ZLSqsSyalms)
- **Design Philosophy**: **Beginner-friendly on the surface** (1-command fresh-PC install, portable username-independent `sim.yaml`, interactive launcher & track switcher, live Speedometer/Lap-Time GUI) and **rigorous underneath** (100% pure real-time 2D LiDAR perception, deterministic 4-car lockstep ROS 2 bridge, authentic default-scale URDF racecars, and verified 10-lap zero-collision evidence).

---

## 🏆 Final Project — 4-Car Static & Dynamic Obstacle Competition (`Sakhir_map_edited_01`)

Complete implementation, 10-lap live ROS 2 verification (`0` collisions across all 4 cars), true-to-scale rendered MP4 videos, automated rosbag runner, and fresh-PC handover documentation:
- **🚀 Fresh-PC Setup & Execution Handover**: [**`HANDOVER.md`**](HANDOVER.md)
- **📘 Full Final Project Technical Report & Oral Defense Q&A**: [**`docs/FINAL_PROJECT.md`**](docs/FINAL_PROJECT.md)
- **📦 Rosbag Recording, Inspection & Replay Guide**: [**`rosbags/README.md`**](rosbags/README.md)

| Challenge | Launch Command | Verified Live ROS 2 Result (`2026-11-30`) | Rosbag (`ros2 bag info/play`, local) | Video Evidence |
| :--- | :--- | :--- | :--- | :--- |
| **1. Static Obstacles** (`Sakhir_map_edited_01`, 1 URDF car) | `./run_race.sh static` | **`10 / 10` laps**, `0` collisions, best **`64.369 s`**, mean `65.100 s`, min clearance `0.251 m` ([CSV](data/final_project/ros_challenge1_static_laps.csv)) | `rosbags/final_project/f1tenth_run_01` (`253.3 MiB`, `660.19 s`, `495,632` msgs) | [`final_project_challenge1_static.mp4`](videos/final_project_challenge1_static.mp4) |
| **2. Dynamic Obstacles** (`Sakhir_map_edited_01`, **4 URDF cars @ 5 m**) | `./run_race.sh dynamic` | **`10 / 10` laps**, **`0` collisions across all 4 cars**, **9 overtakes** (`10.71 s, 32.61 s, 73.11 s` on Lap 1; `3×` per opponent), best **`65.080 s`**, mean `69.015 s` ([CSV](data/final_project/ros_challenge2_dynamic_laps.csv)) | `rosbags/final_project/f1tenth_run_02` (`1.1 GiB`, `967.89 s`, `2,070,209` msgs) | [`final_project_challenge2_dynamic.mp4`](videos/final_project_challenge2_dynamic.mp4) |

> **4-Car Grid & Controllers**: Main car (`ego_racecar`, Blue) runs `main_overtake_node` (`MainOvertakeCore`, `F3`: `cw=0.36 m, b=0.44 m, fov=135°, sg=0.48 m`) at the rear `(31.0954, -23.2884, -2.635)`; 3 authentic default-size URDF F1Tenth opponent cars spawn `5 m`, `10 m`, and `15 m` ahead — Orange `opp_racecar` `(26.7234, -25.7144)`, Green `opp_racecar2` `(22.3514, -28.1404)`, Purple `opp_racecar3` `(17.9794, -30.5664)` — and run `lidar_race_node` (`4.6 / 2.5 m/s`, `side_guard=True`) on the exact unmodified `Sakhir_map_edited_01` map. Both MP4 videos render true-to-scale `0.58 m × 0.31 m` 4-wheel racecars with a `12 m × 12 m` 1:1 Follow-Cam inset.

---

## ⌨️ Quick Start & Master Command Cheatsheet (In Exact Execution Order)

Every command in this repository—from first-time clone and automated installation to launching the 4-car challenges, recording rosbags, switching circuits, and running headless benchmarks—is ordered below in sequence:

### 📋 Quick-Reference Command Table

| Step | Shortcut (`./run_race.sh`) | Native ROS 2 / Script Equivalent | What It Does |
| :--- | :--- | :--- | :--- |
| **1. Clone & Enter** | `git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git && cd F1Tenth_Multicar` | *(Same)* | Downloads `F1Tenth_Multicar` with all 13 bundled maps, controllers, CSV logs, and videos |
| **2. Install & Build** | `./setup_f1tenth.sh` | `source /opt/ros/humble/setup.bash && colcon build --symlink-install` | Auto-installs ROS 2, `f1tenth_gym`, `rosbag2-zstd`, `ffmpeg`, builds workspace & runs live physics smoke test |
| **3a. Challenge 2 (4-Car Dynamic)** | **`./run_race.sh dynamic`** *(menu default)* | `ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic` | **Launches 4 URDF cars @ 5 m spacing on `Sakhir_map_edited_01` + RViz2 + Live GUI** |
| **3b. Challenge 1 (Static Obstacles)** | **`./run_race.sh static`** | `ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static` | Launches 1 URDF car (`main_overtake_node`) on `Sakhir_map_edited_01` + RViz2 + Live GUI |
| **3c. Record 10-Lap Rosbag** | — | `./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true` | Runs 10-lap live ROS 2 challenge, records `zstd` bag, stops cleanly & prints `ros2 bag info` |
| **4a. Single-Car All-in-One** | `./run_race.sh race` | `ros2 launch f1tenth_gym_ros race_launch.py controller:=lidar` | Launches 1-car Simulator + RViz2 + Adaptive LiDAR AI (`lidar` / `qualifier` / `gap`) |
| **4b. Two-Terminal Sim** | `./run_race.sh sim` | `ros2 launch f1tenth_gym_ros gym_bridge_launch.py` | Terminal 1: Launches simulator + map server + RViz2 alone (waits for Terminal 2 AI) |
| **4c. Two-Terminal AI** | `./run_race.sh overtake` \| `lidar` \| `qualifier` \| `gap` | `ros2 run controllers main_overtake_node` *(or `lidar_race_node`, `qualifier_node`, `gap_node`)* | Terminal 2: Runs chosen pure-LiDAR controller node + Live Telemetry GUI |
| **5. Switch Track (13 Circuits)** | `./run_race.sh map` | `./scripts/switch_map.sh Sakhir_map_edited_01` *(or `Sakhir_map`, `Zandvoort_map`, etc.)* | Sets portable `map_path` + verified safe spawn `(sx, sy, stheta)` in `sim.yaml` & rebuilds |
| **6. Headless Verifiers** | `./run_race.sh bench` | `python3 scripts/competition_sim.py --mode dynamic --laps 10` *(or `scripts/benchmark_sakhir_lidar.py`)* | Fast headless RK4 10-lap verification + CSV & `.pkl` trajectory export |
| **7. Render Evidence Video** | — | `python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4` | Renders `1280×720` H.264 MP4 with 1:1 scale 4-wheel cars + `12 × 12 m` Follow-Cam |
| **8. Tuning Guide & Topics** | `./run_race.sh guide` | `less docs/GUIDE_RUN_REFLECT_IMPROVE.md` · `ros2 topic echo /lap_count` | Opens tuning manual or monitors live `/lap_count`, `/lap_time`, `/best_lap_time`, `/race_telemetry` |

---

### 🚀 Copy-Paste Command Blocks (Sorted by Workflow)

#### A. First-Time Setup & Build (Run Once on Any Fresh Ubuntu / WSL2 PC)
```bash
git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git
cd F1Tenth_Multicar
./setup_f1tenth.sh
```

#### B. Workflow 1 — Final Project 4-Car & Static Challenges (`Sakhir_map_edited_01`)
```bash
# Interactive launcher (Default Option 1 = 4-Car Dynamic Challenge)
./run_race.sh

# Direct 1-command launches (RViz2 + 4 authentic URDF racecars + Live GUI):
./run_race.sh dynamic    # Challenge 2: 1 Ego (rear) + 3 Opponents @ 5 m spacing
./run_race.sh static     # Challenge 1: Static obstacles (1 Ego car)

# Automated 10-lap live ROS 2 run + zstd rosbag recording (pass 'false' for headless):
./scripts/run_challenge.sh static  rosbags/final_project/f1tenth_run_01 true
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true

# Headless 10-lap verification & MP4 rendering:
python3 scripts/competition_sim.py --mode static  --laps 10 --csv data/final_project/challenge1_static_laps.csv  --log data/final_project/static.pkl
python3 scripts/competition_sim.py --mode dynamic --laps 10 --num-opp 3 --csv data/final_project/challenge2_dynamic_laps.csv --log data/final_project/dynamic.pkl
python3 scripts/render_video.py data/final_project/static.pkl  videos/final_project_challenge1_static.mp4
python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4
```

#### C. Workflow 2 — Single-Car Racing Modes (All-in-One or Two-Terminal)
```bash
# All-in-One single-car race (Simulator + RViz2 + AI in 1 command):
./run_race.sh race
# Native ROS 2 equivalent (controller:=lidar | qualifier | gap):
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch f1tenth_gym_ros race_launch.py controller:=lidar

# Two-Terminal ROS 2 workflow:
# Terminal 1:
./run_race.sh sim
# Terminal 2 (choose one):
./run_race.sh overtake    # Main F3 Overtaking Controller (main_overtake_node)
./run_race.sh lidar       # Version 2: Stable 10-Stage Adaptive LiDAR AI (lidar_race_node)
./run_race.sh qualifier   # Version 3: Fast-Start Qualifier Time-Attack AI (qualifier_node)
./run_race.sh gap         # Version 1: Constant-Trim Endurance AI (gap_node)
```

#### D. Track Switching Commands (All 13 Bundled F1Tenth Circuits)
```bash
./scripts/switch_map.sh                       # Open interactive 13-track selector menu
./scripts/switch_map.sh Sakhir_map_edited_01  # Final Project Edited Sakhir GP (Default)
./scripts/switch_map.sh Sakhir_map            # Official Bahrain Sakhir GP
./scripts/switch_map.sh Catalunya_map         # Circuit de Barcelona-Catalunya
./scripts/switch_map.sh Sepang_map            # Sepang International Circuit
./scripts/switch_map.sh Zandvoort_map         # Circuit Zandvoort
./scripts/switch_map.sh BrandsHatch_map       # Brands Hatch Circuit
./scripts/switch_map.sh Budapest_map          # Hungaroring (Budapest)
./scripts/switch_map.sh Oschersleben_map      # Motorsport Arena Oschersleben
./scripts/switch_map.sh SaoPaulo_map          # Interlagos (São Paulo)
./scripts/switch_map.sh Spielberg_map         # Red Bull Ring (Spielberg)
./scripts/switch_map.sh Spielberg_obs_map     # Spielberg with Static Obstacles
./scripts/switch_map.sh levine                # UPenn Levine Hall
./scripts/switch_map.sh levineB               # UPenn Levine Hall Variant B
```

#### E. Benchmarking, Live Telemetry & Rosbag Replay
```bash
# Single-car Sakhir GP headless 10-lap benchmark (~15 s, no GUI needed)
./run_race.sh bench                # or: python3 scripts/benchmark_sakhir_lidar.py

# Inspect or replay recorded ROS 2 rosbags
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/sakhir_gp_10_laps
ros2 bag play rosbags/sakhir_gp_10_laps --rate 0.5

# Inspect live ROS 2 telemetry topics while a race is running
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 topic list
ros2 topic echo /lap_count
ros2 topic echo /lap_time
ros2 topic echo /best_lap_time
ros2 topic echo /race_telemetry

# View verified CSV telemetry logs
column -t -s, data/final_project/ros_challenge2_dynamic_laps.csv
column -t -s, data/final_project/ros_challenge1_static_laps.csv
column -t -s, data/lap_times_sakhir_v2_fast.csv

# Manual clean workspace rebuild after editing code
source /opt/ros/humble/setup.bash
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash
```

> 📖 **Looking to tune parameters or diagnose telemetry?**
> Read the [**Master Guide to Run, Reflect, and Improve (`docs/GUIDE_RUN_REFLECT_IMPROVE.md`)**](docs/GUIDE_RUN_REFLECT_IMPROVE.md) (or run `./run_race.sh guide`) for telemetry explanations, CSV columns, and the Symptom $\rightarrow$ Diagnosis $\rightarrow$ Fix tuning matrix.

---

## 📑 Table of Contents

### 🟢 Quick Navigation & Assets
1. [Visual Map of All Files ("Where Is Everything?")](#1-visual-map-of-all-files-where-is-everything)
2. [Included 13-Track F1Tenth Circuit Catalog (`./scripts/switch_map.sh`)](#2-included-13-track-f1tenth-circuit-catalog-scriptsswitch_mapsh)
3. [Project Overview, Controller Modes & Sakhir GP Circuit Analysis](#3-project-overview-controller-modes--sakhir-gp-circuit-analysis)

### 🔬 Deep-Dive Engineering Reference
4. [ROS 2 System Architecture & Communication Interfaces (1–4 Agents, Topics & QoS)](#4-ros-2-system-architecture--communication-interfaces-14-agents-topics--qos)
5. [Mathematical Formulation & 7-Stage Algorithmic Approach](#5-mathematical-formulation--7-stage-algorithmic-approach)
6. [Telemetry System: Lap Counter, Lap Timer, Live GUI Window & 3D RViz HUD](#6-telemetry-system-lap-counter-lap-timer-live-gui-window--3d-rviz-hud)
7. [Hyperparameter Reference Table & Tuning Strategy](#7-hyperparameter-reference-table--tuning-strategy)
8. [Detailed Manual Installation & Configuration (All Ubuntu & ROS 2 Versions)](#8-detailed-manual-installation--configuration-all-ubuntu--ros-2-versions)
9. [Experimental Results, Lap Distance, Fastest Lap & Video Evidence](#9-experimental-results-lap-distance-fastest-lap--video-evidence)
10. [Oral Project Defense Preparation Guide (Q&A)](#10-oral-project-defense-preparation-guide-qa)

---

## 🧭 1. Visual Map of All Files ("Where Is Everything?")

Every path listed below exists directly in this repository:

| What Do You Want To Do? | Exact File / Script | Who It's For |
| :--- | :--- | :--- |
| **Fresh-PC Installation & Execution Handover** | [`HANDOVER.md`](HANDOVER.md) | New PC / Grading |
| **Final Project 4-Car Technical Report & Results** | [`docs/FINAL_PROJECT.md`](docs/FINAL_PROJECT.md) | Competition / Oral Defense |
| **Step-by-Step Run, Reflect & Improve Master Guide** | [`docs/GUIDE_RUN_REFLECT_IMPROVE.md`](docs/GUIDE_RUN_REFLECT_IMPROVE.md) | Everyone |
| **Install everything automatically (ROS 2 + `f1tenth_gym` + build + smoke test)** | [`setup_f1tenth.sh`](setup_f1tenth.sh) | Fresh Ubuntu / WSL2 |
| **Launch 4-car challenges, simulator, RViz2, or any AI controller** | [`run_race.sh`](run_race.sh) | Everyone |
| **4-Car Static & Dynamic ROS 2 Challenge Launcher** | [`src/f1tenth_gym_ros/launch/challenge_launch.py`](src/f1tenth_gym_ros/launch/challenge_launch.py) | Final Project / Multi-Agent |
| **All-in-One Single-Car ROS 2 Launcher** | [`src/f1tenth_gym_ros/launch/race_launch.py`](src/f1tenth_gym_ros/launch/race_launch.py) | Single-Car Racing |
| **Automated 10-Lap Live ROS 2 Challenge + `zstd` Rosbag Runner** | [`scripts/run_challenge.sh`](scripts/run_challenge.sh) | Verification & Evidence |
| **Headless 4-Car Competition Verifier & Overtake Counter** | [`scripts/competition_sim.py`](scripts/competition_sim.py) | Fast Physics Verification |
| **True-to-Scale 4-Wheel F1Tenth Video Renderer (`1280×720` H.264)** | [`scripts/render_video.py`](scripts/render_video.py) | Video Evidence |
| **Switch between all 13 bundled circuits + auto-set safe spawn pose** | [`scripts/switch_map.sh`](scripts/switch_map.sh) | Everyone |
| **Single-Car Headless 10-Lap Sakhir Benchmark** | [`scripts/benchmark_sakhir_lidar.py`](scripts/benchmark_sakhir_lidar.py) | Tuning & Verification |
| **Inspect / tune the Main 4-Car Overtaking Controller (`F3`)** | [`src/controllers/controllers/main_overtake_core.py`](src/controllers/controllers/main_overtake_core.py) & [`main_overtake_node.py`](src/controllers/controllers/main_overtake_node.py) | Main Ego Car |
| **Inspect / tune the Adaptive LiDAR / Opponent Controller (V2)** | [`src/controllers/controllers/lidar_race_core.py`](src/controllers/controllers/lidar_race_core.py) & [`lidar_race_node.py`](src/controllers/controllers/lidar_race_node.py) | Opponents & Single-Car V2 |
| **Inspect / tune the Fast-Start Qualifier Controller (V3)** | [`src/controllers/controllers/qualifier_core.py`](src/controllers/controllers/qualifier_core.py) & [`qualifier_node.py`](src/controllers/controllers/qualifier_node.py) | Qualifying Time Attack |
| **Inspect / tune the Core 7-Stage Follow-the-Gap Math Engine** | [`src/controllers/controllers/ftg_core.py`](src/controllers/controllers/ftg_core.py) | Core Algorithm |
| **Inspect the Version 1 Endurance Controller (`v1.0-stable`)** | [`src/controllers/controllers/gap_node.py`](src/controllers/controllers/gap_node.py) | Endurance Reference |
| **Customize the Live Speedometer & Lap-Time GUI Window** | [`src/controllers/controllers/telemetry_gui.py`](src/controllers/controllers/telemetry_gui.py) | Live Telemetry UI |
| **Configure active map, 1–4 agent poses, and LiDAR parameters** | [`src/f1tenth_gym_ros/config/sim.yaml`](src/f1tenth_gym_ros/config/sim.yaml) | Simulator Config |
| **Inspect 1–4 Agent Lockstep Bridge & Portable Map Resolver** | [`src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py`](src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py) & [`gym_bridge_launch.py`](src/f1tenth_gym_ros/launch/gym_bridge_launch.py) | ROS 2 Bridge |
| **Browse all 13 bundled track maps (`.png` + `.yaml`)** | [`src/f1tenth_gym_ros/maps/`](src/f1tenth_gym_ros/maps/) | Track Assets |
| **Inspect / replay ROS 2 Rosbags (`zstd` compressed)** | [`rosbags/README.md`](rosbags/README.md) · [`rosbags/sakhir_gp_10_laps/`](rosbags/sakhir_gp_10_laps/) · [☁️ Google Drive Archive](https://drive.google.com/drive/folders/1_ETWOQtrtOtv5eGqhltqqdkV9DJ3L_pQ?usp=drive_link) | Bag Evidence |
| **View verified Final Project & Sakhir GP CSV/trajectory logs** | [`data/final_project/`](data/final_project/) · [`data/lap_times_sakhir_v2_fast.csv`](data/lap_times_sakhir_v2_fast.csv) · [`data/lap_time_gains_sakhir.csv`](data/lap_time_gains_sakhir.csv) | Competition Logs |
| **Watch rendered 4-Car & Sakhir GP demonstration videos** | [`videos/final_project_challenge2_dynamic.mp4`](videos/final_project_challenge2_dynamic.mp4) · [`videos/final_project_challenge1_static.mp4`](videos/final_project_challenge1_static.mp4) · [`videos/Sakhir_GP_10_Laps_Demonstration.mp4`](videos/Sakhir_GP_10_Laps_Demonstration.mp4) | Video Evidence |

<details>
<summary><strong>📂 Click to expand Complete Repository Map (Verified Against Files on Disk)</strong></summary>

```text
F1Tenth_Multicar/
├── README.md                                # ⭐ Master project guide, command cheatsheet & engineering reference
├── HANDOVER.md                              # ⭐ Fresh-PC installation, verification & execution handover
├── setup_f1tenth.sh                         # ⭐ 1-command automated OS/ROS 2/f1tenth_gym/colcon installer + smoke test
├── run_race.sh                              # ⭐ Interactive launcher (dynamic / static / race / sim / overtake / lidar / qualifier / gap / map / bench / guide)
├── data/                                    # ⭐ Verified 10-lap CSV telemetry, trajectory logs & time-gain tables
│   ├── final_project/                       # Final Project 4-car & static obstacle verified logs
│   │   ├── challenge1_static_laps.csv       # Headless Challenge 1 10-lap CSV (best: 65.110 s, 0 col)
│   │   ├── challenge2_dynamic_laps.csv      # Headless Challenge 2 4-car 10-lap CSV (9 overtakes, 0 col)
│   │   ├── ros_challenge1_static_laps.csv   # Live ROS 2 Challenge 1 10-lap CSV (best: 64.369 s, 0 col)
│   │   ├── ros_challenge2_dynamic_laps.csv  # Live ROS 2 Challenge 2 4-car 10-lap CSV (best: 65.080 s, 0 col)
│   │   ├── ros_challenge1_gains.csv         # Live ROS 2 Challenge 1 lap-delta log
│   │   ├── ros_challenge2_gains.csv         # Live ROS 2 Challenge 2 lap-delta log
│   │   ├── static.pkl                       # Saved 10-lap trajectory log for render_video.py (Challenge 1)
│   │   └── dynamic.pkl                      # Saved 4-car 10-lap trajectory log for render_video.py (Challenge 2)
│   ├── f1tenth_lap_summary.csv              # Baseline Sakhir GP 10-lap summary export (best: 38.840 s)
│   ├── f1tenth_race_telemetry.csv           # 100 Hz full-race telemetry (43,039 samples)
│   ├── lap_times_sakhir_v2_fast.csv         # Version 2 verified 10-lap telemetry log (matched to rosbag)
│   ├── lap_time_gains_sakhir.csv            # Per-lap & cumulative time-gained log (T0 -> T9)
│   ├── lap_times_sakhir_qualifier.csv       # Version 3 Qualifier telemetry log
│   └── lap_times_sakhir.csv                 # Version 1 Endurance telemetry log (tag: v1.0-stable)
├── rosbags/                                 # ⭐ Compressed ROS 2 Humble rosbag recordings & guide
│   ├── README.md                            # Complete record / info / play / RViz2 playback procedure
│   └── sakhir_gp_10_laps/                   # 10-lap Sakhir GP run (zstd splits; final_project bags gitignored for size)
├── scripts/                                 # ⭐ Verification, rendering, rosbag & track-switching scripts
│   ├── run_challenge.sh                     # End-to-end live ROS 2 challenge launcher + zstd bag recorder
│   ├── competition_sim.py                   # Headless RK4 verifier with unwrapped centerline overtake counter
│   ├── render_video.py                      # True-to-scale 0.58 x 0.31 m 4-wheel car MP4 renderer + 12 x 12 m Follow-Cam
│   ├── switch_map.sh                        # 1-command interactive track switcher for all 13 bundled maps
│   └── benchmark_sakhir_lidar.py            # Single-car headless 10-lap + cooldown physics verifier
├── docs/                                    # ⭐ Technical reports, guides, plots & inline demo animation
│   ├── FINAL_PROJECT.md                     # Complete Final Project 4-car report, lap tables & Oral Defense Q&A
│   ├── GUIDE_RUN_REFLECT_IMPROVE.md         # Master step-by-step Run, Reflect & Improve tuning guide
│   ├── CONTROLLER_TUTORIAL.md               # Standalone single-car controller tutorial & reference
│   ├── README_es.md                         # Original upstream Spanish F1Tenth setup reference
│   ├── Sakhir_GP_10_Laps_Demo.gif           # Inline browser-playable Sakhir GP demonstration animation
│   └── comparison_trajectories.png          # Sakhir GP 10-lap racing line & velocity comparison plot
├── videos/                                  # ⭐ Rendered MP4 evidence & tutorial recordings
│   ├── final_project_challenge1_static.mp4  # Challenge 1 10-lap 1:1 scale evidence video (3.6M, 130.40 s)
│   ├── final_project_challenge2_dynamic.mp4 # Challenge 2 4-car 10-lap 1:1 scale evidence video (4.7M, 138.65 s)
│   ├── Sakhir_GP_10_Laps_Demonstration.mp4  # Full 1080p60 Sakhir GP single-car demonstration video
│   └── ...                                  # Reference simulator setup & teleoperation MP4 videos
├── img/                                     # Architecture & system diagrams
├── Laboratories/                            # Official F1Tenth Labs 1–7 reference guides
└── src/                                     # ⭐ Core ROS 2 Workspace Packages (Controllers, Sim, Maps)
    ├── controllers/                         # ROS 2 Autonomous Racing Controllers Package
    │   ├── package.xml                      # ROS 2 dependencies manifest
    │   ├── setup.py                         # Console scripts: main_overtake_node, lidar_race_node, qualifier_node, gap_node, etc.
    │   └── controllers/
    │       ├── main_overtake_core.py        # Main Ego Car F3 Follow-the-Gap + Side-Wall Guard overtaking core
    │       ├── main_overtake_node.py        # Main Ego Car ROS 2 Node + Lap Counter + GUI + RViz HUD + CSV Logger
    │       ├── ftg_core.py                  # Core 7-stage Physics-Informed Follow-the-Gap math engine
    │       ├── lidar_race_core.py           # Version 2 Adaptive LiDAR core + Opponent robot core + Straightaway DRS
    │       ├── lidar_race_node.py           # Version 2 / Parameterized Opponent ROS 2 Node (/opp_scan{,2,3})
    │       ├── qualifier_core.py            # Version 3: Fast-Start Qualifier Core (Q-T6..Q-T8)
    │       ├── qualifier_node.py            # Version 3 ROS 2 Qualifier Node
    │       ├── telemetry_gui.py             # Dark-Mode Tkinter Live Speedometer & Lap-Time Window
    │       ├── gap_node.py                  # Version 1 ROS 2 Node (Endurance Champion, tag: v1.0-stable)
    │       ├── ftg_core_v1_stable.py        # Archival backup of Version 1 core
    │       ├── gap_node_v1_stable.py        # Archival backup of Version 1 node
    │       └── {mpc,pid,purepursuit,rrt,ttc}_node.py  # Reference laboratory controller nodes
    ├── f1tenth_gym_ros/                     # ROS 2 1–4 Agent Simulator Bridge & 13-Map Package
    │   ├── setup.py                         # Installs launch/, config/, and all 13 maps/ into ROS 2 share/
    │   ├── config/sim.yaml                  # Portable map_path ('Sakhir_map_edited_01'), num_agent: 4 & 4-car spawns
    │   ├── f1tenth_gym_ros/gym_bridge.py    # 1–4 agent lockstep RK4 bridge (sync barrier + odoms-before-scans + 300 ms watchdog)
    │   ├── launch/challenge_launch.py       # Challenge 1 (static) & Challenge 2 (4-car dynamic) unified launcher
    │   ├── launch/race_launch.py            # Single-car all-in-one launcher (Sim + Bridge + RViz2 + AI)
    │   ├── launch/gym_bridge_launch.py      # Standalone simulator launcher with portable map resolution
    │   ├── launch/gym_bridge.rviz           # RViz2 layout with 4 URDF RobotModels (Transient Local QoS) + LapCounterHUD
    │   ├── launch/{ego,opp,opp2,opp3}_racecar.xacro  # Authentic default-scale URDF racecars (Blue, Orange, Green, Purple)
    │   └── maps/                            # All 13 bundled F1Tenth maps (.png + .yaml = 26 files)
    └── path_planning/                       # Waypoint recorder utilities
```
</details>

---

## 🏁 2. Included 13-Track F1Tenth Circuit Catalog (`./scripts/switch_map.sh`)

All 12 official circuits (`Mapas-F1Tenth` + `Mapas-F1Tenth-v2` + Spielberg & Levine) plus the competition **`Sakhir_map_edited_01`** map are bundled in [`src/f1tenth_gym_ros/maps/`](src/f1tenth_gym_ros/maps/) and installed automatically by `colcon build`. Every track has a **verified drivable starting pose** so the car never spawns inside a wall:

| # | Track Name (`map_path`) | Circuit Description | Resolution (`m/px`) | Verified Start Pose `(sx, sy, stheta)` | Spawn Clearance | One-Command Switch |
| :-: | :--- | :--- | :---: | :---: | :---: | :--- |
| 1 | **`Sakhir_map_edited_01`** ★ | **Edited Bahrain Sakhir GP — Static & 4-Car Final Project (Default)** | `0.05695` | `(31.0954, -23.2884, -2.635)` | Clear lane (`+0.65 m` off wavy line) | `./scripts/switch_map.sh Sakhir_map_edited_01` |
| 2 | **`Sakhir_map`** | **Official Bahrain Sakhir GP (Single-Car Competition Track)** | `0.05695` | `(30.78, -22.72, -2.635)` | `1.12 m` | `./scripts/switch_map.sh Sakhir_map` |
| 3 | **`Catalunya_map`** | Circuit de Barcelona-Catalunya (Spain) | `0.06016` | `(0.00, 0.00, -2.145)` | `1.23 m` | `./scripts/switch_map.sh Catalunya_map` |
| 4 | **`Sepang_map`** | Sepang International Circuit (Malaysia) | `0.05944` | `(0.00, 0.00, 0.096)` | `1.22 m` | `./scripts/switch_map.sh Sepang_map` |
| 5 | **`Zandvoort_map`** | Circuit Zandvoort (Netherlands) | `0.05109` | `(0.00, 0.00, 1.220)` | `1.01 m` | `./scripts/switch_map.sh Zandvoort_map` |
| 6 | **`BrandsHatch_map`** | Brands Hatch Circuit (United Kingdom) | `0.05005` | `(0.00, 0.00, 0.279)` | `1.27 m` | `./scripts/switch_map.sh BrandsHatch_map` |
| 7 | **`Budapest_map`** | Hungaroring / Budapest (Hungary) | `0.06446` | `(0.00, 0.00, -0.618)` | `1.25 m` | `./scripts/switch_map.sh Budapest_map` |
| 8 | **`Oschersleben_map`** | Motorsport Arena Oschersleben (Germany) | `0.04295` | `(0.00, 0.00, -0.248)` | `0.95 m` | `./scripts/switch_map.sh Oschersleben_map` |
| 9 | **`SaoPaulo_map`** | Interlagos / São Paulo (Brazil) | `0.04877` | `(0.00, 0.00, -1.258)` | `1.10 m` | `./scripts/switch_map.sh SaoPaulo_map` |
| 10 | **`Spielberg_map`** | Red Bull Ring / Spielberg (Austria) | `0.05796` | `(0.00, 0.00, 0.000)` | `1.09 m` | `./scripts/switch_map.sh Spielberg_map` |
| 11 | **`Spielberg_obs_map`** | Red Bull Ring with Static Obstacles | `0.05796` | `(0.00, 0.00, 0.000)` | `1.09 m` | `./scripts/switch_map.sh Spielberg_obs_map` |
| 12 | **`levine`** | UPenn Levine Hall (Indoor Hallway) | `0.05000` | `(0.00, 0.00, 0.000)` | `0.67 m` | `./scripts/switch_map.sh levine` |
| 13 | **`levineB`** | UPenn Levine Hall Variant B | `0.05000` | `(0.00, 0.00, 0.000)` | `0.82 m` | `./scripts/switch_map.sh levineB` |

### How Portable Zero-Config `sim.yaml` Resolution Works
In the original F1Tenth template, hardcoding `/home/<username>/...` inside `sim.yaml` broke every time another user cloned the repository. We upgraded [`setup.py`](src/f1tenth_gym_ros/setup.py), [`challenge_launch.py`](src/f1tenth_gym_ros/launch/challenge_launch.py), [`gym_bridge_launch.py`](src/f1tenth_gym_ros/launch/gym_bridge_launch.py), and [`gym_bridge.py`](src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py) so that:
1. All **13 bundled maps** are installed directly into ROS 2's package share directory (`share/f1tenth_gym_ros/maps/`).
2. `sim.yaml` stores only a portable map name (`map_path: 'Sakhir_map_edited_01'`). At launch time, `resolve_map_path()` resolves `<package_share>/maps/<map_name>` automatically—meaning **it works out-of-the-box on any computer and any Linux username without editing `sim.yaml`**.

---

## 🎯 3. Project Overview, Controller Modes & Sakhir GP Circuit Analysis

All four autonomous controllers in this repository drive **100% from real-time 2D `/scan` LiDAR rays** (zero pre-mapped waypoints, global racelines, or inter-agent communication in the control law):

| Controller Mode | Command | Strategy & Best Use Case | Fastest Lap | Min Clearance | Collisions (10 Laps) |
| :--- | :--- | :--- | :---: | :---: | :---: |
| **F3: 4-Car Overtaking AI** (`main_overtake_node`) | `./run_race.sh dynamic` / `static` | **Final Project Main Car (`Sakhir_map_edited_01`)**: `135°` FOV, `cw=0.36 m`, `b=0.44 m`, `side_guard=0.48 m`, `11.0 / 3.2 m/s`; passes 3 slower URDF robots cleanly | **`64.369 s`** *(Static)* / **`65.080 s`** *(4-Car Dynamic, 9 passes)* | **`0.243 – 0.251 m`** | **0 / 10 (all 4 cars)** ✅ |
| **V2: Stable 10-Stage Adaptive** (`lidar_race_node`) | `./run_race.sh lidar` *(also drives Opponents 1–3)* | **All-Rounder (`Sakhir_map`) & Opponent AI**: Starts safe on `T0`, climbs to `T8`/`T9` + DRS + Cooldown Stop; parameterized (`4.6 / 2.5 m/s`, `side_guard=True`) for opponents | **`38.490 s`** *(Sakhir GP)* | **`0.495 – 0.537 m`** | **0 / 10** ✅ |
| **V3: Fast-Start Qualifier** (`qualifier_node`) | `./run_race.sh qualifier` | **Fast-Start Live ROS Qualifying (`Sakhir_map`)**: Starts at `Q-T6` (`39.8 s`) $\rightarrow$ `Q-T7` (`38.6 s`) $\rightarrow$ `Q-T8` (`38.41 s`) with `T0` instant mid-lap downshift | **`38.410 s`** (`16.22 m/s`) | **`0.494 – 0.593 m`** | **0 / 10** ✅ |
| **V1: Endurance Champion** (`gap_node`) | `./run_race.sh gap` | **Constant-Trim Endurance (`Sakhir_map`, `v1.0-stable`)**: Uniform laps (`~38.9 s`) | **`38.880 s`** | **`0.534 m`** | **0 / 10** ✅ |

### Geometric Challenges of Sakhir GP (`Sakhir_map`)
- **4 High-Speed Straights (`25–30+ m`)**: Require a `2.18°` straightaway steering deadband and Open-Corridor LiDAR DRS Lookahead to reach `16.2+ m/s` (`58.4 km/h`) without micro-steering oscillation throttling speed.
- **3 Tight $180^\circ$ Hairpins (Turn 1, Top Hairpin `(63.9, 46.0)`, Inner Hairpin `(47.4, 27.1)`)**: Require a `140°` forward FOV crop and **Hairpin Direction-Hold Lock** so the LiDAR does not latch onto open asphalt *behind* the front axle mid-turn.
- **2 Rapid S-Curve Chicanes (`(33.2, -20.2)` & `(20.0, 43.8)`)**: Require a **Symmetrical Disparity Extender (`car_width_safety = 0.34 m`)** and **Uncoupled Wall-Proximity Dampener** to eliminate inside curb clipping under live ROS 2 latency.

---

## 🏗️ 4. ROS 2 System Architecture & Communication Interfaces (1–4 Agents, Topics & QoS)

### 4.1 High-Level Architecture Map

```text
+-------------------------------------------------------+
|                F1Tenth Gym ROS Bridge                 |
|  (1–4 Agent Lockstep RK4 Physics + 13 Bundled Maps)   |
+---------------+-----------------------+---------------+
                |                       |
                | /scan                 | /ego_racecar/odom
                | (/opp_scan{,2,3})     | (/opp_racecar{,2,3}/odom)
                v                       v
+-------------------------------------------------------+
|  Node: main_overtake_node / lidar_race_node / etc.    |
|  (odom_sub before scan_sub; odoms-before-scans sync)  |
|                                                       |
|  1. Forward FOV Crop (135° / 140°) & 5-Beam Filter    |
|  2. Symmetrical Disparity Extender (0.36 / 0.34 m)    |
|  3. Dynamic Safety Bubble (0.44 / 0.52 m)             |
|  4. Adaptive Threshold Max-Gap & Hairpin Lock         |
|  5. Convolved Apex-Biased Target Selection (λ = 0.08) |
|  6. Scan-Deduplicated Velocity-Scheduled PD Steering  |
|  7. Kinematic Trail-Braking + Side-Wall Guard + DRS   |
|  8. Adaptive Pace Manager & Active Steered Cooldown   |
+-------+---------------+---------------+---------------+
        |               |               |
        | /drive        | /lap_hud_...  | /ftg_trajectory_marker
        | (/opp_drive*) | /ftg_hud_...  | & /lap_count, /lap_time
        v               v               v
+---------------+   +-----------------------------------+   +-------------------------------+
|  1–4 URDF     |   |              RViz 2               |   |  Separate Live Telemetry GUI  |
|  Racecars     |   | (4 URDF RobotModels with          |   | (Speedometer, Lap Timer,      |
|  (Actuation)  |   |  Transient Local QoS + 3D HUD)    |   |  Time Gains & Lap Table)      |
+---------------+   +-----------------------------------+   +-------------------------------+
```

```mermaid
flowchart TB
    subgraph SIM["F1Tenth Simulation & Visualization Layer (f1tenth_gym_ros)"]
        GYM["f1tenth_gym Physics Engine\n(1–4 Agents, 100 Hz RK4 + Pacejka Tire Model\n+ 2D Ray-Marching LiDAR)"]
        BRIDGE["gym_bridge Node\n(Startup Sync Barrier + Lockstep Tick\n+ odoms-before-scans + Portable Map Resolver)"]
        MAP["nav2_map_server\n(13 Bundled Track Maps)"]
        RVIZ["RViz2 GUI\n(4 Default-Scale URDF RobotModels,\nTransient Local QoS & 3D HUD)"]
        GYM <-->|"Gym step() / obs"| BRIDGE
        MAP -->|"/map (OccupancyGrid)"| RVIZ
    end

    subgraph CTRL["Autonomous Reactive Racing Controllers (controllers package)"]
        NODE["MainOvertakeNode / LidarRaceNode / QualifierRaceNode\n(main_overtake_node.py / lidar_race_node.py / qualifier_node.py)"]
        CORE["MainOvertakeCore / RealLidarRaceCore / QualifierLidarCore\n& FollowGapCore (Pure NumPy)"]
        GUI["RaceTelemetryGUI Window\n(telemetry_gui.py - 10 Hz Tkinter)"]
        CSV["CSV Telemetry Logger\n(data/final_project/ & data/lap_times_*.csv)"]
        NODE <--> CORE
        NODE --> GUI
        NODE --> CSV
    end

    BRIDGE -->|"/scan, /opp_scan{,2,3} (LaserScan)"| NODE
    BRIDGE -->|"/ego_racecar/odom, /opp_racecar{,2,3}/odom"| NODE
    NODE -->|"/drive, /opp_drive{,2,3} (AckermannDriveStamped)"| BRIDGE
    NODE -->|"/lap_hud_markers, /ftg_hud_marker, /ftg_trajectory_marker"| RVIZ
```

### 4.2 ROS 2 Communication Interfaces Table

| Topic | Message Type | Direction | Rate / Trigger | System Role |
| :--- | :--- | :---: | :---: | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | **Subscribed** | `250 Hz` | Primary perception input (`1080` beams, `270°` FOV in `ego_racecar/laser`). Sole basis for all steering, braking, and safety downshifts. |
| `/ego_racecar/odom` | `nav_msgs/msg/Odometry` | **Subscribed** | `250 Hz` | Provides scalar velocity $v_x$ for velocity-scheduled PD damping and pose $(x, y, \psi)$ strictly for start/finish lap counting & distance logging. |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | **Subscribed** | Event | Detects RViz2 *2D Pose Estimate* resets and automatically resets lap counts, timers, and pace trim. |
| `/drive` | `ackermann_msgs/msg/AckermannDriveStamped` | **Published** | `250 Hz` | Actuation output commanding front-wheel `steering_angle` ($\pm 0.4189\text{ rad}$) and target `speed` ($\text{m/s}$) in frame `ego_racecar/base_link`. |
| `/lap_hud_markers` | `visualization_msgs/msg/MarkerArray` | **Published** | `10 Hz` | Combined RViz2 marker array carrying the 3D floating HUD (`id=1`), LiDAR target sphere (`id=2`), and decimated 3D racing line (`id=3`). |
| `/ftg_hud_marker` | `visualization_msgs/msg/Marker` | **Published** | `10 Hz` | Renders a 3D `TEXT_VIEW_FACING` HUD attached to **`ego_racecar/base_link`** (`z = 1.6 m`) showing live `Trim`, `Lap`, `Time`, `Dist`, `Best`, and `Speed`. |
| `/ftg_target_marker` | `visualization_msgs/msg/Marker` | **Published** | `10 Hz` | Renders a 3D green sphere (`Marker.SPHERE`) in **`ego_racecar/laser`** at the selected best LiDAR goal point. |
| `/ftg_trajectory_marker` | `visualization_msgs/msg/Marker` | **Published** | `10 Hz` | Draws a decimated (`1.5 m` spacing, max `300` pts) 3D orange `LINE_STRIP` trajectory in frame **`map`** with `< 0.1 ms` serialization overhead. |
| `/lap_count` | `std_msgs/msg/Int32` | **Published** | Per Lap | Broadcasts completed lap count (`1..10`) for grading and external monitors. |
| `/lap_time` & `/best_lap_time` | `std_msgs/msg/Float32` | **Published** | Per Lap | Broadcasts last lap duration and fastest lap time (simulation seconds). |
| `/race_telemetry` | `std_msgs/msg/String` | **Published** | End of Race | Publishes final 10-lap race summary string. |

---

## 🧮 5. Mathematical Formulation & 7-Stage Algorithmic Approach

Our reactive control engine ([`ftg_core.py`](src/controllers/controllers/ftg_core.py) + [`lidar_race_core.py`](src/controllers/controllers/lidar_race_core.py)) executes a deterministic **7-stage mathematical pipeline** on every `/scan` callback:

### Stage 1: Field-of-View (FOV) Cropping & 5-Point Spatial Convolution Smoothing
Raw LiDAR beams are sanitized (`NaN` $\rightarrow 0$, $+\infty \rightarrow R_{\max} = 30.0\text{ m}$), smoothed with a 5-ray uniform spatial kernel to suppress angled-wall quantization spikes, and cropped to the forward $\pm 70.0^\circ$ ($140.0^\circ$) cone so rear straightaways never create false gaps inside $180^\circ$ hairpins:
$$r_{\text{smooth}}[i] = \frac{1}{5} \sum_{m=-2}^{2} \text{clip}\!\big(r[i + m],\; 0.0,\; R_{\max}\big), \qquad r_{\text{fov}}[i] = \begin{cases} r_{\text{smooth}}[i], & |\alpha_{\min} + i\,\Delta\alpha| \le 70.0^\circ \\ 0.0, & \text{otherwise} \end{cases}$$

### Stage 2: Symmetrical Disparity Extender (Obstacle & Apex Masking)
Whenever adjacent beams exhibit a sharp radial jump $|r_{\text{fov}}[i+1] - r_{\text{fov}}[i]| > \delta_{\text{disp}}$ ($\delta_{\text{disp}} = 0.35\text{ m}$), the closer distance $d_{\text{near}} = \min(r_{\text{fov}}[i], r_{\text{fov}}[i+1])$ is extended across adjacent beams spanning the virtual chassis safety width $w_{\text{safe}} = 0.34\text{ m}$ ($> 0.31\text{ m}$ physical width, symmetrical `inside_width_scale = 1.0`):
$$\Delta\theta = \arctan\!\left(\frac{w_{\text{safe}}}{\max(d_{\text{near}},\, 0.10)}\right), \qquad N_{\text{samples}} = \left\lceil \frac{\Delta\theta}{\Delta\alpha} \right\rceil$$

### Stage 3: Dynamic Safety Bubble
Around the closest positive obstacle point $(i_{\min}, d_{\min})$ inside the forward FOV, all rays within radius $R_{\text{bubble}} = 0.52\text{ m}$ are zeroed out:
$$N_{\text{bubble}} = \left\lceil \frac{\arctan\!\big(R_{\text{bubble}} \,/\, \max(d_{\min},\, 0.10)\big)}{\Delta\alpha} \right\rceil, \qquad r_{\text{proc}}\big[i_{\min} - N_{\text{bubble}} : i_{\min} + N_{\text{bubble}}\big] = 0.0$$

### Stage 4: Cascading Adaptive Threshold Max-Gap Detection & Hairpin Direction-Hold Lock
Free-space gaps $g = [i_{\text{start}}, i_{\text{end}})$ are extracted across cascading thresholds $T_{\text{gap}} \in \{1.50, 0.80, 0.30, 0.00\}\text{ m}$ and scored by angular width $L_g$, normalized mean depth $\bar{r}_g / R_{\max}$, and directional continuity $\gamma_{\text{dir}}$:
$$S_g = L_g \cdot \left((1 - w_d) + w_d\,\frac{\bar{r}_g}{R_{\max}}\right) \cdot \gamma_{\text{dir}}(\theta_{\text{mid},g}, \theta_{\text{prev}}), \qquad w_d = 0.18$$
When approaching tight hairpins ($d_{\text{front}} < 8.5\text{ m}$ and $|\delta_{\text{prev}}| > 0.14\text{ rad}$), **Hairpin Direction-Hold Lock** locks candidate gaps sharing $\text{sgn}(\delta_{\text{prev}})$, eliminating discontinuous mid-corner steering flips.

### Stage 5: 80-Beam Convolved Best-Point & Apex-Biased Target Selection
An 80-beam sliding convolution locates the deepest smooth exit ray $i_{\text{peak}}$, blended $92\% / 8\%$ ($\lambda = 0.08$) with the geometric gap midpoint $i_{\text{mid}}$:
$$C[i] = \frac{1}{80}\sum_{j=-40}^{40} r_{\text{proc}}[i+j], \qquad i_{\text{best}} = \text{round}\!\Big((1 - \lambda)\,i_{\text{peak}} + \lambda\,i_{\text{mid}}\Big), \qquad \theta_{\text{target}} = \alpha_{\min} + i_{\text{best}}\,\Delta\alpha$$

### Stage 6: 250 Hz Scan-Deduplicated, Velocity-Scheduled PD Steering Law
Duplicate `/scan` callbacks between `100 Hz` physics steps are deduplicated via a 5-ray fingerprint so derivative damping is never zeroed out. Proportional gain $K_p = 0.76$ is scheduled with velocity $v$ and smoothed ($\alpha_s = 0.10$):
$$\gamma(v) = \text{clip}\!\Big(1.0 - 0.03\max(0.0,\, v - 6.0),\; 0.55,\; 1.0\Big)$$
$$\delta_{\text{pd}} = K_p\,\gamma(v)\,\theta_{\text{target}} + K_d\,\Delta\theta_{\text{target}}, \qquad \delta_k = \text{clip}\!\Big((1 - \alpha_s)\,\delta_{\text{pd}} + \alpha_s\,\delta_{k-1},\; -\delta_{\max},\; +\delta_{\max}\Big)$$

### Stage 7: Physics-Informed Velocity Profile, Straightaway DRS & Adaptive Pace Evolution
1. **Dynamic Closing-Rate Trail-Braking ($v_{\text{brake}}$)**:
   $$d_{\text{margin,dyn}} = d_{\text{margin}} + k_{\text{entry}}\,\max(0, d_{\text{front,prev}} - d_{\text{front}})\,v, \qquad v_{\text{brake}} = \sqrt{v_{\min}^2 + 2\,a_{\text{brake}}\,\max(0.0,\, d_{\text{eff}} - d_{\text{margin,dyn}})}$$
2. **Bicycle Lateral Tire Friction Limit with Straightaway Deadband ($v_{\text{lat}}$, $\delta_{\text{deadband}} = 2.18^\circ$, $L = 0.3302\text{ m}$)**:
   $$\delta_{\text{lat}} = \max\!\big(0.0,\; \max(|\delta_k|, 0.72|\theta_{\text{target}}|) - \delta_{\text{deadband}}\big), \qquad v_{\text{lat}} = \sqrt{\frac{a_{\text{lat,max}}\,L}{\tan(\delta_{\text{lat}})}}$$
3. **Pure-LiDAR Straightaway DRS & 10-Stage Adaptive Pace (`T0` $\rightarrow$ `T9`)**:
   - On open straightaways ($|\delta_k| < 0.038\text{ rad}$, $d_{\text{front}} > 14.2\text{ m}$, unmasked forward cone $r_{\text{raw,p40}} > 18.0\text{ m}$, $d_{\min} > 0.62\text{ m}$), accelerates using the unmasked LiDAR range up to `16.22 m/s`, immediately returning to disparity-masked trail-braking before corner entry.
   - Promotes up to `+2` trims per lap when `lap_min_clearance > 0.630 m` and performs an **instant mid-lap safety downshift to `T0`** whenever `min_range < 0.48 m`.
4. **Post-Lap-10 Active Steered Cooldown Braking**:
   When Lap 10 completes, commands `speed = 0.0` while continuing active LiDAR steering (`steer, _ = self.core.step(...)`) until `current_vel <= 0.05 m/s` (`0.966 m` clearance during stop).

---

## ⏱️ 6. Telemetry System: Lap Counter, Lap Timer, Live GUI Window & 3D RViz HUD

- **4-Condition Anti-False-Trigger Hysteresis Lap Counter**: Latches start/finish pose $(x_0, y_0, \psi_0)$ on the first odometry message, arms once $d > 8.0\text{ m}$ and $D_{\text{lap}} > 150.0\text{ m}$, and triggers a completed lap only when $d < 2.4\text{ m}$, $t_{\text{lap}} > 20.0\text{ s}$, $D_{\text{lap}} > 280.0\text{ m}$, and $|\psi - \psi_0| < 1.0\text{ rad}$.
- **Euclidean Lap Distance Integration**: $D_{\text{lap}} = \sum_{k=1}^{K} \sqrt{(x_k - x_{k-1})^2 + (y_k - y_{k-1})^2}$.
- **Separate Live Speedometer & Lap-Time GUI Window ([`telemetry_gui.py`](src/controllers/controllers/telemetry_gui.py))**: Opens automatically alongside the terminal and RViz2, displaying a `10 Hz` digital speedometer (`m/s` & `km/h`), animated speed bar, live lap counter & stopwatch, best lap, cumulative time saved, and a live lap-by-lap records table.
- **3D Floating RViz2 HUD (`ego_racecar/base_link`) & Trajectory (`map`)**: Publishes `/lap_hud_markers`, `/ftg_hud_marker`, `/ftg_target_marker`, and `/ftg_trajectory_marker`.

---

## ⚙️ 7. Hyperparameter Reference Table & Tuning Strategy

| Parameter | Symbol | Default Value (`lidar_race_core.py`) | Engineering Role |
| :--- | :---: | :---: | :--- |
| `fov_angle_deg` | $2\theta_{\text{fov}}$ | `140.0°` ($\pm 70^\circ$) | Eliminates rear-corridor false gaps inside $180^\circ$ hairpins. |
| `preprocess_conv_size` | $W$ | `5` beams | 5-point spatial smoothing suppressing single-ray wall spikes. |
| `disparity_thresh` | $\delta_{\text{disp}}$ | `0.35 m` | Depth jump threshold triggering virtual chassis corner masking. |
| `car_width_safety` / `inside_width_scale` | $w_{\text{safe}}$ | `0.34 m` / `1.0` | Symmetrical safety margin (`> 0.31 m` car width) preventing chicane clipping. |
| `bubble_radius` | $R_{\text{bubble}}$ | `0.52 m` | Protective zeroing bubble around the closest LiDAR obstacle. |
| `best_point_conv_size` / `use_weighted_center` | $K, \lambda$ | `80`, `0.08` | Smooths gap depth and biases `92%` toward the deepest corner-exit ray. |
| `steer_gain` / `steer_deriv_gain` / `steer_smoothing` | $K_p, K_d, \alpha_s$ | `0.76`, `0.15`, `0.10` | Velocity-scheduled PD steering with scan deduplication. |
| `deadband_rad` | $\delta_{\text{deadband}}$ | `0.038 – 0.042 rad` | Straightaway deadband preventing micro-steer from capping top speed. |
| `min_speed` / `max_speed` (`T0` $\rightarrow$ `T9`) | $v_{\min}, v_{\max}$ | `4.20–6.25` / `16.20–18.85 m/s` | Progressive apex & straightaway speed envelope. |
| `a_lat_max` / `a_brake` (`T0` $\rightarrow$ `T9`) | $a_{\text{lat}}, a_{\text{brake}}$ | `9.00–12.90` / `7.20–8.15 m/s²` | Progressive lateral tire grip & trail-braking authority. |

---

## 🚀 8. Detailed Manual Installation & Configuration (All Ubuntu & ROS 2 Versions)

### Option A — Automated 1-Command Setup (Recommended for Fresh PCs & WSL2)
```bash
git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git
cd F1Tenth_Multicar
./setup_f1tenth.sh
```
*(Installs ROS 2 if missing, all required APT packages, `rosbag2-compression-zstd`, `ffmpeg`, pinned Python scientific libraries, `f1tenth_gym`, WSL2 RViz2 `llvmpipe` + GLSL 1.20 map shader fix, clean `colcon build --symlink-install`, and runs a live 1-tick `f110_gym` + `MainOvertakeCore` smoke test.)*

### Option B — Manual Quick Setup (If You Already Have ROS 2 & `f1tenth_gym` Installed)
```bash
git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git
cd F1Tenth_Multicar
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Launch 4-Car Dynamic Challenge (Zero sim.yaml edits needed!):
./run_race.sh dynamic
# Or two-terminal single-car workflow:
# Terminal 1: ros2 launch f1tenth_gym_ros gym_bridge_launch.py
# Terminal 2: ros2 run controllers lidar_race_node
```

<details>
<summary><strong>🛠️ Option C — Complete Manual Installation From Scratch (Fresh Ubuntu 20.04 / 22.04 / 24.04)</strong></summary>

| Component | Recommended / Tested | Compatible Alternatives |
| :--- | :--- | :--- |
| **OS** | Ubuntu 22.04 LTS (Native or Windows 10/11 WSL2) | Ubuntu 20.04 LTS / Ubuntu 24.04 LTS |
| **ROS 2** | ROS 2 Humble Hawksbill (`ROS_DISTRO=humble`) | ROS 2 Foxy (`20.04`) / ROS 2 Jazzy (`24.04`) |
| **Python & Physics** | Python `3.10.12`, `f1tenth_gym`, `gym==0.19.0`, `numpy==1.22.0`, `setuptools==58.2.0`, `pip<24.1`, `python3-tk`, `ffmpeg` | Append `--break-system-packages` and use `numpy<2.0` on Ubuntu 24.04 |

```bash
# 1. Locale + ROS 2 APT Repository
sudo apt update && sudo apt install -y locales software-properties-common curl gnupg lsb-release build-essential git
sudo locale-gen en_US en_US.UTF-8 && sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository universe -y && sudo apt update
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 2. Install ROS 2 Desktop + Simulation, Rosbag & Media Packages (replace humble with foxy/jazzy on 20.04/24.04)
sudo apt update && sudo apt install -y \
  ros-humble-desktop ros-humble-rviz2 ros-humble-ackermann-msgs ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-teleop-twist-keyboard ros-humble-tf-transformations ros-humble-rosbag2-compression-zstd \
  python3-colcon-common-extensions python3-rosdep python3-pip python3-tk ffmpeg

# 3. Install f1tenth_gym & exact verified Python libraries (matches setup_f1tenth.sh & HANDOVER.md)
python3 -m pip install --upgrade "pip<24.1" "setuptools==58.2.0" "wheel<0.40.0"
python3 -m pip install \
  "gym==0.19.0" "numpy==1.22.0" "scipy>=1.7.3,<1.12.0" "numba>=0.55.2" \
  "Pillow>=9.0.1" "PyYAML>=5.3.1" "pyglet<1.5" "pyopengl" \
  "transforms3d>=0.4.1" "shapely>=1.8.5" "matplotlib>=3.5.0,<3.9.0"
git clone https://github.com/f1tenth/f1tenth_gym.git ~/f1tenth_gym
(cd ~/f1tenth_gym && python3 -m pip install -e . --no-build-isolation --no-deps)

# 4. Build this workspace
git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git ~/F1Tenth_Multicar
cd ~/F1Tenth_Multicar && source /opt/ros/humble/setup.bash
python3 -m pip uninstall -y coverage || true
sudo apt purge -y python3-coverage || true
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash
```
*(WSL2 users: add `export LIBGL_ALWAYS_SOFTWARE=1` and `export GALLIUM_DRIVER=llvmpipe` to `~/.bashrc` to prevent black RViz2 map textures — handled automatically by `./setup_f1tenth.sh` and `./run_race.sh`.)*
</details>

---

## 📊 9. Experimental Results, Lap Distance, Fastest Lap & Video Evidence

### Performance Summary on Sakhir GP (`Sakhir_map` — 10-Lap Run)

| Evaluation Metric | Recorded Value | Status |
| :--- | :---: | :---: |
| **Test 1 — Consecutive Collision-Free Laps** | `10 / 10 laps` (`0 Collisions` + Active Steered Cooldown Stop to `0.00 m/s`) | ✅ Completed |
| **Test 2 — Fastest Single-Lap Time (Live-ROS-Verified)** | **`38.410 s`** (`qualifier_node` `Q-T8`) / **`38.490 s`** (`lidar_race_node` `T8`) / **`38.891 s`** (Live RViz2) | ✅ Completed |
| **Single-Lap Time Gained vs. Sighting Lap 1** | **`+5.270 s`** (`43.760 s` $\rightarrow$ `38.490 s` in Adaptive Mode) | ✅ Verified |
| **Cumulative Time Saved Across 10 Laps** | **`+38.600 s`** (Logged to [`data/lap_time_gains_sakhir.csv`](data/lap_time_gains_sakhir.csv)) | ✅ Verified |
| **Distance Traveled per Lap (Racing Line)** | `~438.9 m / lap` (`4,389.3 m` over 10 laps via `/ego_racecar/odom`) | ✅ Verified |
| **Peak Velocity on Main Straight** | **`16.22 m/s`** (`58.4 km/h`) | ✅ Verified |
| **Global Minimum Wall Clearance** | **`0.494 m` – `0.593 m`** (`0.966 m` during post-Lap-10 cooldown stop) | ✅ Verified |
| **RViz 3D HUD & Trajectory Visualization** | Active via `/lap_hud_markers` (`ego_racecar/base_link`) & `/ftg_trajectory_marker` (`map`) | ✅ Verified |
| **Separate Live GUI Speed & Lap-Time Window** | Active via `RaceTelemetryGUI` ([`telemetry_gui.py`](src/controllers/controllers/telemetry_gui.py)) | ✅ Verified |

### Complete 10-Lap Stable Adaptive Telemetry & Time-Gain Table (`lidar_race_node.py`)

| Lap # | Pace Trim | Lap Time (`s`) | Gain vs. Lap 1 (`s`) | Delta vs. Prev (`s`) | Cumul. Saved (`s`) | Lap Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Lap 1** | `T0` | `43.760 s` | `+0.000 s` | `+0.000 s` | `+0.000 s` | `439.10 m` | `14.67 m/s` | `0.615 m` |
| **Lap 2** | `T1` | `42.280 s` | **`+1.480 s`** | `+1.480 s` | `+1.480 s` | `438.98 m` | `14.88 m/s` | `0.641 m` |
| **Lap 3** | `T3` | `40.620 s` | **`+3.140 s`** | `+1.660 s` | `+4.620 s` | `438.99 m` | `15.44 m/s` | `0.663 m` |
| **Lap 4** | `T5` | `39.620 s` | **`+4.140 s`** | `+1.000 s` | `+8.760 s` | `438.97 m` | `15.71 m/s` | `0.658 m` |
| **Lap 5** | `T7` | `38.990 s` | **`+4.770 s`** | `+0.630 s` | `+13.530 s` | `438.89 m` | `15.92 m/s` | `0.571 m` |
| **Lap 6** | `T8` | **`38.490 s`** ★ | **`+5.270 s`** ★ | `+0.500 s` | `+18.800 s` | `438.76 m` | `16.01 m/s` | `0.536 m` |
| **Lap 7** | `T8` | `38.760 s` | **`+5.000 s`** | `-0.270 s` | `+23.800 s` | `438.86 m` | `16.13 m/s` | `0.539 m` |
| **Lap 8** | `T8` | `38.760 s` | **`+5.000 s`** | `+0.000 s` | `+28.800 s` | `438.89 m` | `16.06 m/s` | `0.537 m` |
| **Lap 9** | `T8` | `38.850 s` | **`+4.910 s`** | `-0.090 s` | `+33.710 s` | `438.89 m` | **`16.17 m/s`** | `0.495 m` |
| **Lap 10** | `T7` | `38.870 s` | **`+4.890 s`** | `-0.020 s` | **`+38.600 s`** | `438.95 m` | `16.02 m/s` | `0.552 m` |
| **Cooldown Stop** | `Active Steer` | `1.300 s` | — | `16.02 -> 0.05 m/s` | — | `11.10 m` | — | **`0.966 m`** |

<p align="center">
  <img src="docs/comparison_trajectories.png" width="90%" />
  <br />
  <em>Sakhir GP 10-Lap Racing Line & Velocity Profile Comparison</em>
</p>

---

### 🎥 Video Evidence (YouTube & Inline Browser Playback)

<p align="center">
  <a href="https://www.youtube.com/watch?v=ZLSqsSyalms">
    <img src="docs/Sakhir_GP_10_Laps_Demo.gif" width="92%" alt="Sakhir GP 10-Lap Autonomous Racing Demonstration" />
  </a>
  <br />
  <em>🎬 Inline Browser Playback — Sakhir GP Autonomous Racing + Live Lap Counter & Timer (Click animation to watch on YouTube)</em>
</p>

- ▶️ **Watch Baseline Sakhir GP Video on YouTube**: [https://www.youtube.com/watch?v=ZLSqsSyalms](https://www.youtube.com/watch?v=ZLSqsSyalms)
- 📥 **Final Project 4-Car & Static Rendered MP4s**: [`videos/final_project_challenge2_dynamic.mp4`](videos/final_project_challenge2_dynamic.mp4) · [`videos/final_project_challenge1_static.mp4`](videos/final_project_challenge1_static.mp4)
- 📥 **Play / Download Sakhir GP 1080p60 MP4**: [`videos/Sakhir_GP_10_Laps_Demonstration.mp4`](videos/Sakhir_GP_10_Laps_Demonstration.mp4) ([Direct Raw MP4 Stream](https://github.com/Bishal-yeti/F1Tenth_Multicar/raw/main/videos/Sakhir_GP_10_Laps_Demonstration.mp4))
- 📦 **ROS 2 Bag Recording (10 Laps, `zstd` compressed)**: [`rosbags/sakhir_gp_10_laps/`](rosbags/sakhir_gp_10_laps/) — Inspect & replay with `ros2 bag info rosbags/sakhir_gp_10_laps` and `ros2 bag play rosbags/sakhir_gp_10_laps` ([Rosbag Procedure](rosbags/README.md))
- ☁️ **Download All Rosbags (Google Drive Archive)**: [https://drive.google.com/drive/folders/1_ETWOQtrtOtv5eGqhltqqdkV9DJ3L_pQ?usp=drive_link](https://drive.google.com/drive/folders/1_ETWOQtrtOtv5eGqhltqqdkV9DJ3L_pQ?usp=drive_link)

### 📊 Recorded Video CSV vs. ROS 2 Rosbag Cross-Run Comparison

| Dataset / Run | Source File | Total 10-Lap Time | Lap 1 (`T0`) | Fastest Lap (`T9`) | Peak Speed | Min Clearance |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **Video Run Export (`100 Hz` CSV)** | [`data/f1tenth_lap_summary.csv`](data/f1tenth_lap_summary.csv) & [`f1tenth_race_telemetry.csv`](data/f1tenth_race_telemetry.csv) | `405.341 s` | `43.091 s` | **`38.840 s`** | `15.70 m/s` | `0.612 m` |
| **ROS 2 Rosbag Run (`zstd` Bag)** | [`rosbags/sakhir_gp_10_laps/`](rosbags/sakhir_gp_10_laps/) & [`data/lap_times_sakhir_v2_fast.csv`](data/lap_times_sakhir_v2_fast.csv) | `405.071 s` | `43.191 s` | **`39.070 s`** | `15.69 m/s` | `0.622 m` |
| **Difference (`Δ`)** | Cross-Run Reproducibility | **`0.270 s` (`0.07%`)** | `0.100 s` | `0.230 s` | `0.01 m/s` | `0.010 m` |

---

## 🗣️ 10. Oral Project Defense Preparation Guide (Q&A)

1. **Q: Is `main_overtake_node` / `lidar_race_node` running 100% on real-time LiDAR data?**
   - **A:** Yes. Both `MainOvertakeCore.step()` and `RealLidarRaceCore.step()` receive only `(scan_msg.ranges, scan_msg.angle_min, scan_msg.angle_increment, self.current_vel)`. Zero pre-mapped waypoints, $(x, y)$ coordinates, or inter-agent communication are used for steering or velocity control. Odometry is used solely as a stopwatch gate to count laps and log CSV metrics.
2. **Q: Why did you set the 3D HUD marker `header.frame_id` to `ego_racecar/base_link`?**
   - **A:** `gym_bridge.py` publishes the ego vehicle's TF tree under `ego_racecar/base_link` and `ego_racecar/laser` (children of `map`). Using `ego_racecar/base_link` attaches the 3D floating HUD directly above the car with zero TF errors.
3. **Q: Why does your repository work on any Ubuntu user's machine without editing `sim.yaml`?**
   - **A:** We updated `src/f1tenth_gym_ros/setup.py` to install all 13 bundled maps into ROS 2's package share directory (`share/f1tenth_gym_ros/maps/`), and added `resolve_map_path()` in `challenge_launch.py`, `gym_bridge_launch.py`, and `gym_bridge.py` so portable map names like `map_path: 'Sakhir_map_edited_01'` resolve dynamically regardless of Linux username or workspace location.
4. **Q: How does Active Steered Cooldown Braking prevent a crash after Lap 10 finishes?**
   - **A:** Crossing the Sakhir finish line at high speed requires stopping runway ($d = v^2 / 2a_{\max}$). Instead of locking `steering_angle = 0.0` and calling `sys.exit(0)` while moving, the node commands `speed = 0.0` while continuing to run live LiDAR steering (`steer, _ = self.core.step(...)`) until `current_vel <= 0.05 m/s`, then exits cleanly.

*(For 4-car lockstep bridge, `Transient Local` URDF QoS, and overtaking Q&As, see [`docs/FINAL_PROJECT.md`](docs/FINAL_PROJECT.md#5-deliverables--oral-defense-quick-reference).)*
