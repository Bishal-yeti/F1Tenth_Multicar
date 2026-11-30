# Final Project — Reactive Follow-the-Gap Competition (`Sakhir_map_edited_01`)

This document describes the complete implementation, execution instructions, and verified 10-lap headless + live ROS 2 results for the Autonomous Vehicles Final Project on the **Sakhir** circuit (`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.{png,yaml}`).

> 🚀 **Fresh-PC Installation & Full Continuation Guide**: [`HANDOVER.md`](../HANDOVER.md)

---

## 1. Reactive Controller Approach

Every vehicle drives purely from real-time 2D LiDAR scans (`1080` beams over `270°`, `4.7 rad` FOV, zero map oracle or inter-agent communication during control):

- **Main (Ego) Car — `main_overtake_node` ([`main_overtake_core.py`](../src/controllers/controllers/main_overtake_core.py) + [`main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py))**:
  1. **Scan Pre-processing**: Clip invalid/`inf` returns to `30.0 m`, apply a 5-beam moving-average smoother, and crop to the forward `135°` cone (`fov_angle_deg = 135.0`).
  2. **Disparity Extender**: Detect depth jumps `> 0.32 m` (walls, static obstacles, wavy track markers, dots, and other cars) and extend the nearer range symmetrically by `car_width_safety = 0.36 m` (calibrated to clear the narrowed `~0.85 m` inner V-hairpin throat without clipping in 4-car traffic).
  3. **Follow-the-Gap Target Selection (`mode='ftg_pd'`)**: Zero a `bubble_radius = 0.44 m` bubble around the closest obstacle so passing slower robots on curves does not erase the corner-exit opening, then pick the deepest smooth ray (`best_point_conv_size = 80`, `use_weighted_center = 0.08`, `gap_depth_weight = 0.18`).
  4. **Close-Range Side-Wall Guard (`side_guard_dist = 0.48 m`)**: Monitors left (`+15°..+85°`), right (`-85°..-15°`), and nose (`±15°`) sectors; applies proportional away-from-wall repulsion (up to `0.30 rad`) and smooth speed scaling when overtaking side-by-side near barriers.
  5. **Kinematics Speed & PD Steering**: Velocity-scaled PD steering (`steer_gain = 0.76`, `steer_deriv_gain = 0.15`, `steer_smoothing = 0.10`, clipped to `±0.4189 rad`) with braking (`a_brake = 6.2 m/s²`, `safety_margin = 1.75 m`), lateral grip (`a_lat_max = 7.5 m/s²`), `min_speed = 3.2 m/s`, `max_speed = 11.0 m/s`, and straightaway DRS.

- **3 Opponent Robot Cars — `lidar_race_node` ([`lidar_race_node.py`](../src/controllers/controllers/lidar_race_node.py) + [`lidar_race_core.py`](../src/controllers/controllers/lidar_race_core.py))**:
  All three additional F1Tenth racecars run our previous project's `lidar_race_node` (`RealLidarRaceCore` with `adaptive_pace=False`, `side_guard=True`, `max_speed=4.6 m/s`, `min_speed=2.5 m/s`) on isolated `/opp_scan{,2,3}`, `/opp_racecar{,2,3}/odom`, and `/opp_drive{,2,3}` topics with `enable_gui=False, enable_hud=False, enable_csv=False, stop_after_target_laps=False`.

---

## 2. Code Structure & 4-Robot URDF Simulation

| File | Role |
| :--- | :--- |
| [`src/controllers/controllers/main_overtake_core.py`](../src/controllers/controllers/main_overtake_core.py) | Dedicated pure-NumPy Follow-the-Gap + Side-Wall Guard overtaking core (`F3`: `cw=0.36`, `b=0.44`, `fov=135°`, `sg=0.48`) |
| [`src/controllers/controllers/main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py) | Main-car ROS 2 node: `odom_sub` before `scan_sub`, lap counter, lap timer, CSV logging, Tkinter telemetry GUI, RViz2 3D HUD (no sphere target), active cooldown stop after Lap 10 |
| [`src/controllers/controllers/lidar_race_core.py`](../src/controllers/controllers/lidar_race_core.py) | Previous project's `RealLidarRaceCore` + shared `apply_straightaway_drs()` and `side_guard` logic |
| [`src/controllers/controllers/lidar_race_node.py`](../src/controllers/controllers/lidar_race_node.py) | Previous project's ROS 2 node, parameterized (`scan_topic`, `odom_topic`, `drive_topic`, `robot_frame`) to drive all 3 opponent robots (`odom_sub` before `scan_sub`) |
| [`src/controllers/controllers/ftg_core.py`](../src/controllers/controllers/ftg_core.py) | Core 7-stage Follow-the-Gap & Disparity-Extender engine |
| [`src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py`](../src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py) | F1Tenth Gym ROS 2 bridge generalized to **1–4 real URDF F1Tenth robot cars** with startup subscription sync barrier, `qos=1` command queues, `odoms`-before-`scans` lockstep publishing (`300 ms` watchdog), and `0.01 s`-aligned `sim_steps` timestamps |
| [`src/f1tenth_gym_ros/launch/ego_racecar.xacro`](../src/f1tenth_gym_ros/launch/ego_racecar.xacro), [`opp_racecar.xacro`](../src/f1tenth_gym_ros/launch/opp_racecar.xacro), [`opp_racecar2.xacro`](../src/f1tenth_gym_ros/launch/opp_racecar2.xacro), [`opp_racecar3.xacro`](../src/f1tenth_gym_ros/launch/opp_racecar3.xacro) | Authentic default `0.3302 × 0.2032 × 0.10 m` (`0.58 × 0.31 m` footprint) F1Tenth URDF racecar models (Blue Ego, Orange Opp 1, Green Opp 2, Purple Opp 3; displayed with `Transient Local` QoS in [`gym_bridge.rviz`](../src/f1tenth_gym_ros/launch/gym_bridge.rviz)) |
| [`src/f1tenth_gym_ros/launch/challenge_launch.py`](../src/f1tenth_gym_ros/launch/challenge_launch.py) | Unified ROS 2 launch file for `mode:=static` (1 robot) and `mode:=dynamic` (4 robots @ `5 m`) + optional `ros2 bag record` |
| [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) & [`.yaml`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.yaml) | Exact user-edited Sakhir map (`2000×2000`, `0.05695 m/px`, origin `[-26.16613846019197, -46.60161969973893, 0.000000]`) with every obstacle, wavy line, and marker dot preserved intact |
| [`scripts/competition_sim.py`](../scripts/competition_sim.py) | Headless RK4 verifier with unwrapped centerline overtake tracking & all-agent collision check |
| [`scripts/render_video.py`](../scripts/render_video.py) | Renders `1280×720` H.264 evidence videos with true-to-scale `0.58 m × 0.31 m` 4-wheel F1Tenth racecars, `12 m × 12 m` 1:1 Follow-Cam inset, live lap counter, lap timer, and overtake HUD |
| [`scripts/run_challenge.sh`](../scripts/run_challenge.sh) | End-to-end ROS 2 runner: launches challenge, records zstd rosbag, stops cleanly after 10 laps |

> **Lap Counter & Lap Timer (`main_overtake_node.py`)**: Arms the start/finish pose from the first `/ego_racecar/odom` message at `(31.0954, -23.2884, -2.635 rad)`. After leaving the start zone (`dist > 8.0 m` and lap distance `> 150.0 m`), each forward crossing within `gate_radius = 6.0 m` (`elapsed_lap > 20.0 s`, `distance > 280.0 m`, `yaw_diff < 1.3 rad`) increments `/lap_count`, publishes `/lap_time` and `/best_lap_time`, updates `/lap_hud_markers` and `RaceTelemetryGUI`, writes a row to CSV in `data/final_project/`, and performs an active steered cooldown stop after Lap 10.

---

## 3. Execution Instructions

### Build Once (or run `./setup_f1tenth.sh` on a fresh PC — see [`HANDOVER.md`](../HANDOVER.md))
```bash
cd ~/F1Tenth_Final_Project
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Challenge 1 — Static Obstacles (10 Laps, RViz2 + Live Telemetry GUI)
```bash
./run_race.sh static
# or directly:
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static
```

### Challenge 2 — Dynamic Obstacles (4 URDF Robots @ 5 m Spacing, Ego at Rear, 10 Laps)
```bash
./run_race.sh dynamic
# or directly:
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic opp_max_speed:=4.6 opp_min_speed:=2.5
```
Consecutive `5.0 m` starting formation anchored at the original Sakhir spawn `(30.78, -22.72, -2.635)` `+0.65 m` laterally into the clear lane (`stheta = -2.635 rad`, heading down the bottom-right straightaway):
- **Main Car (`ego_racecar`, Blue, `main_overtake_node`)**: `(31.0954, -23.2884)` *(rear of formation)*
- **Robot 1 (`opp_racecar`, Orange, `opp_lidar_1` / `lidar_race_node`)**: `(26.7234, -25.7144)` *(`5.0 m` ahead)*
- **Robot 2 (`opp_racecar2`, Green, `opp_lidar_2` / `lidar_race_node`)**: `(22.3514, -28.1404)` *(`10.0 m` ahead)*
- **Robot 3 (`opp_racecar3`, Purple, `opp_lidar_3` / `lidar_race_node`)**: `(17.9794, -30.5664)` *(`15.0 m` ahead)*

### Recording, Inspecting & Replaying Rosbags
**Automatic (launches challenge + records zstd-compressed rosbag + stops cleanly after 10 laps):**
```bash
./scripts/run_challenge.sh static  rosbags/final_project/f1tenth_run_01 true
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
```
*(Pass `false` instead of `true` as the 3rd argument for headless mode.)*

**Manual recording (standard ROS 2 command):**
```bash
mkdir -p rosbags/final_project && cd rosbags/final_project
ros2 bag record -a -o f1tenth_run_01
# Press Ctrl+C when the 10 laps finish
```

**Verify & Replay Recorded Rosbags:**
```bash
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_01
ros2 bag info rosbags/final_project/f1tenth_run_02

# Replay at normal or half speed:
ros2 bag play rosbags/final_project/f1tenth_run_01
ros2 bag play rosbags/final_project/f1tenth_run_01 --rate 0.5
```

### Headless Verification & Video Rendering
```bash
python3 scripts/competition_sim.py --mode static  --laps 10 --csv data/final_project/challenge1_static_laps.csv  --log data/final_project/static.pkl
python3 scripts/competition_sim.py --mode dynamic --laps 10 --num-opp 3 --csv data/final_project/challenge2_dynamic_laps.csv --log data/final_project/dynamic.pkl
python3 scripts/render_video.py data/final_project/static.pkl  videos/final_project_challenge1_static.mp4
python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4
```

---

## 4. Verified Results (`2026-11-30`, Exact User-Edited Sakhir Map)

### Summary Across Both Challenges

| Challenge | Environment | Laps | Collisions | Best Lap | Mean Lap | Total Time | Min Clearance | Artifacts |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **1. Static Obstacles** | Headless RK4 (`MainOvertakeCore`) | `10 / 10` | `0` | `65.110 s` *(Lap 7)* | `65.200 s` | `652.0 s` | `0.259 m` | [`challenge1_static_laps.csv`](../data/final_project/challenge1_static_laps.csv), [`static.pkl`](../data/final_project/static.pkl) |
| **1. Static Obstacles** | **Live ROS 2** (`main_overtake_node`) | `10 / 10` | **`0`** | **`64.369 s`** *(Lap 1)* | `65.100 s` | `650.999 s` | `0.251 m` | [`ros_challenge1_static_laps.csv`](../data/final_project/ros_challenge1_static_laps.csv), `f1tenth_run_01` *(local)* |
| **2. Dynamic (4 Robots @ 5 m)** | Headless RK4 (`MainOvertakeCore` + `3× RealLidarRaceCore`) | `10 / 10` | **`0` (all 4 robots)** | `65.050 s` *(Lap 6)* | `69.302 s` | `693.0 s` | `0.257 m` | [`challenge2_dynamic_laps.csv`](../data/final_project/challenge2_dynamic_laps.csv), [`dynamic.pkl`](../data/final_project/dynamic.pkl) |
| **2. Dynamic (4 Robots @ 5 m)** | **Live ROS 2** (`main_overtake_node` + `3× lidar_race_node`) | `10 / 10` | **`0` (all 4 robots)** | **`65.080 s`** *(Lap 6)* | `69.015 s` | `690.154 s` | `0.243 m` | [`ros_challenge2_dynamic_laps.csv`](../data/final_project/ros_challenge2_dynamic_laps.csv), `f1tenth_run_02` *(local)* |

### Challenge 1 — Live ROS 2 Lap-by-Lap Records (`ros_challenge1_static_laps.csv`)

| Lap | Lap Time (`s`) | Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) | Elapsed (`s`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **1 ★** | **`64.369`** | `431.04` | `11.00` | `0.291` | `64.369` |
| 2 | `65.180` | `437.00` | `11.00` | `0.251` | `129.549` |
| 3 | `65.310` | `437.09` | `11.00` | `0.296` | `194.859` |
| 4 | `65.330` | `437.04` | `11.00` | `0.301` | `260.189` |
| 5 | `65.110` | `436.96` | `11.00` | `0.266` | `325.299` |
| 6 | `65.160` | `437.02` | `11.00` | `0.289` | `390.459` |
| 7 | `65.110` | `437.00` | `11.00` | `0.266` | `455.569` |
| 8 | `65.210` | `437.06` | `10.99` | `0.285` | `520.779` |
| 9 | `65.030` | `437.00` | `11.00` | `0.284` | `585.809` |
| 10 | `65.190` | `437.11` | `11.00` | `0.289` | `650.999` |

### Challenge 2 — Live ROS 2 Lap-by-Lap Records (`ros_challenge2_dynamic_laps.csv`) & Verified Overtakes

In the 10-lap headless 4-car verification (`competition_sim.py --mode dynamic --num-opp 3`), unwrapped centerline arc-length tracking confirmed **9 clean overtakes with 0 collisions across all 4 robots** (`end_laps = [10.0, 6.99, 6.99, 7.0]`):
- **First overtakes (Lap 1)**: Robot 1 at **`10.71 s`**, Robot 2 at **`32.61 s`**, Robot 3 at **`73.11 s`**
- **Total clean passes across 10 laps**: `3` passes on Robot 1 (`10.71 s, 275.9 s, 480.6 s`), `3` passes on Robot 2 (`32.61 s, 285.1 s, 495.9 s`), `3` passes on Robot 3 (`73.11 s, 296.0 s, 502.3 s`).
- In **live ROS 2** (`f1tenth_run_02`), all 4 nodes ran in lockstep (`69,113` messages on `/scan`, `/opp_scan{,2,3}`, `/drive`, `/opp_drive{,2,3}`) for the full `690.154 s` simulation with **0 collisions and 0 emergency halts**: all three opponents (`opp_lidar_1` best `98.18 s`, `opp_lidar_2` best `98.21 s`, `opp_lidar_3` best `97.78 s`) completed 6 full laps and reached `~96–97 s` of Lap 7 cleanly while ego completed 10 full laps.

| Lap | Lap Time (`s`) | Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) | Elapsed (`s`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `84.844` | `442.53` | `10.99` | `0.250` | `84.844` |
| 2 | `65.170` | `437.00` | `11.00` | `0.268` | `150.014` |
| 3 | `65.090` | `437.02` | `11.00` | `0.283` | `215.104` |
| 4 | `74.320` | `444.56` | `10.99` | `0.243` | `289.424` |
| 5 | `65.300` | `437.00` | `11.00` | `0.259` | `354.724` |
| **6 ★** | **`65.080`** | `436.97` | `10.99` | `0.300` | `419.804` |
| 7 | `70.640` | `439.72` | `10.96` | `0.270` | `490.444` |
| 8 | `65.340` | `436.83` | `11.00` | `0.277` | `555.784` |
| 9 | `65.300` | `437.08` | `11.00` | `0.256` | `621.084` |
| 10 | `69.070` | `439.38` | `11.00` | `0.301` | `690.154` |

### Rosbag & Video Deliverables (`ros2 bag info`, `ffprobe`)

| Artifact | Challenge | Format & Size | Duration | Details |
| :--- | :--- | :---: | :---: | :--- |
| `rosbags/final_project/f1tenth_run_01` *(local, gitignored)* | Static (1 URDF robot) | SQLite3 + `zstd` (`12` splits, `253.3 MiB`) | `660.19 s` | `495,632` msgs (`/scan` `65,248`, `/drive` `65,188`, `/ego_racecar/odom` `65,248`, `/ego_robot_description` `1`, `/lap_count` `10`, `/lap_time` `10`, `/best_lap_time` `10`) |
| `rosbags/final_project/f1tenth_run_02` *(local, gitignored)* | Dynamic (4 URDF robots @ `5 m`) | SQLite3 + `zstd` (`44` splits, `1.1 GiB`) | `967.89 s` | `2,070,209` msgs (`/scan` & `/opp_scan{,2,3}` `69,113` each, `/drive` & `/opp_drive{,2,3}` `69,113` each, `/ego` & `/opp{,2,3}_robot_description` `1` each, `/lap_count` `10`, `/tf` `1,054,572`) |
| [`videos/final_project_challenge1_static.mp4`](../videos/final_project_challenge1_static.mp4) | Static Obstacles | `1280×720` H.264 (`3.6M`) | `130.40 s` | True-to-scale `0.58 × 0.31 m` 4-wheel racecar + `12 × 12 m` Follow-Cam + live lap counter & timer |
| [`videos/final_project_challenge2_dynamic.mp4`](../videos/final_project_challenge2_dynamic.mp4) | Dynamic (4 Robots @ `5 m`) | `1280×720` H.264 (`4.7M`) | `138.65 s` | All 4 true-to-scale `0.58 × 0.31 m` racecars + `12 × 12 m` Follow-Cam + live overtake & lap HUD |

---

## 5. Deliverables & Oral Defense Quick Reference

### Deliverables Checklist
- **Handover & Fresh-PC Install Guide**: [`HANDOVER.md`](../HANDOVER.md)
- **Exact Edited Map**: [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) & [`.yaml`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.yaml)
- **Documentation**: this file (`docs/FINAL_PROJECT.md`), [`README.md`](../README.md), and [`rosbags/README.md`](../rosbags/README.md)
- **Lap Counter & Lap Timer**: [`main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py) + verified CSV/trajectory logs in [`data/final_project/`](../data/final_project/)
- **Videos & Rosbag Runner**: [`scripts/render_video.py`](../scripts/render_video.py) (`videos/final_project_challenge*.mp4`) & [`scripts/run_challenge.sh`](../scripts/run_challenge.sh)

### Oral Defense Quick Reference
1. **Why a dedicated `main_overtake_node` for the main car vs `lidar_race_node` for the opponents?**
   The 3 additional robots run our previous project's `lidar_race_node` (`RealLidarRaceCore` at `4.6 / 2.5 m/s`, `side_guard=True`), treating the main car as an obstacle from LiDAR alone. Meanwhile, `main_overtake_node` (`MainOvertakeCore`, `F3`) sets `car_width_safety = 0.36 m`, `bubble_radius = 0.44 m`, `fov_angle_deg = 135.0°`, and `side_guard_dist = 0.48 m` so the ego car clears the narrowed `~0.85 m` inner V-hairpin throat without masking corner exits or pinching walls when passing slower robots side-by-side (`9` clean passes in 4-car Dynamic, `0` collisions).
2. **Why did `gym_bridge.py` and the controller nodes need lockstep & callback-order fixes for 4 cars?**
   First, `env.step()` takes `~9.4 ms/tick` with 4 agents, so `gym_bridge` waits in lockstep for all 4 `qos=1` drive commands (`300 ms` watchdog) after all 4 controllers finish subscribing (zero startup skew). Second, registering `odom_sub` before `scan_sub` and publishing `odoms` before `scans` guarantees every controller reads its current velocity on the same tick as its `LaserScan`, keeping live ROS 2 deterministic across all 10 laps (`69,113` matching packets per robot).
3. **Why did RViz2 RobotModel need `Transient Local` durability?**
   In ROS 2 Humble, `robot_state_publisher` publishes `/ego_robot_description`, `/opp_robot_description`, `/opp2_robot_description`, and `/opp3_robot_description` once at startup using `Transient Local` durability. Setting `Durability Policy: Transient Local` in [`gym_bridge.rviz`](../src/f1tenth_gym_ros/launch/gym_bridge.rviz) ensures RViz2 always renders all 4 default-sized (`0.58 m × 0.31 m` footprint) URDF racecar models even if RViz2 finishes loading after `robot_state_publisher`.
4. **How are laps counted and overtaking verified?**
   `main_overtake_node` arms the start pose at `(31.0954, -23.2884, -2.635 rad)`, requires `dist > 8.0 m` and lap distance `> 150.0 m` to arm, and counts crossings within `gate_radius = 6.0 m` (`elapsed_lap > 20.0 s`, `distance > 280.0 m`, `yaw_diff < 1.3 rad`). In offline verification, `scripts/competition_sim.py` projects all 4 cars onto the closed Lap-1 centerline polyline and checks unwrapped arc length `prog[0] > prog[k] + 1.5 m` so weaving behind a lead car is never miscounted as an overtake.
