# Final Project — Reactive Follow-the-Gap Competition (`Sakhir_map_edited_01`)

This document describes the complete implementation, execution instructions, and verified 10-lap headless results for the Autonomous Vehicles Final Project on the **Sakhir** circuit (`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.{png,yaml}`).

> 🚀 **Continuing on another PC?** See [`HANDOVER.md`](../HANDOVER.md) for the complete fresh-PC installation procedure (Ubuntu 22.04 / WSL2) and step-by-step commands to record live ROS 2 bags and render videos.

---

## 1. Reactive Controller Approach

Every vehicle drives purely from real-time 2D LiDAR scans (`1080` beams over `270°`, `4.7 rad` FOV, zero map oracle or inter-agent communication during control):

- **Main (Ego) Car — `main_overtake_node` ([`main_overtake_core.py`](../src/controllers/controllers/main_overtake_core.py) + [`main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py))**:
  1. **Scan Pre-processing**: Clip invalid/`inf` returns to `30.0 m`, apply a 5-beam moving-average smoother, and crop to the forward `140°` cone (`fov_angle_deg = 140.0`).
  2. **Disparity Extender**: Detect depth jumps `> 0.32 m` (walls, static obstacles, wavy track markers, dots, and other cars) and extend the nearer range symmetrically by `car_width_safety = 0.36 m` (calibrated to clear the narrowed `~0.85 m` inner V-hairpin throat without clipping in traffic).
  3. **Follow-the-Gap Target Selection (`mode='ftg_pd'`)**: Zero a `bubble_radius = 0.50 m` bubble around the closest obstacle so passing slower robots on curves does not erase the corner-exit opening, then pick the deepest smooth ray (`best_point_conv_size = 80`, `use_weighted_center = 0.08`, `gap_depth_weight = 0.18`).
  4. **Close-Range Side-Wall Guard (`side_guard_dist = 0.48 m`)**: Monitors left (`+15°..+85°`), right (`-85°..-15°`), and nose (`±15°`) sectors; applies proportional away-from-wall repulsion (up to `0.30 rad`) and smooth speed scaling when overtaking side-by-side near barriers.
  5. **Kinematics Speed & PD Steering**: Velocity-scaled PD steering (`steer_gain = 0.76`, `steer_deriv_gain = 0.15`, `steer_smoothing = 0.10`, clipped to `±0.4189 rad`) with braking (`a_brake = 6.2 m/s²`, `safety_margin = 1.75 m`), lateral grip (`a_lat_max = 7.5 m/s²`), `min_speed = 3.2 m/s`, `max_speed = 11.0 m/s`, and straightaway DRS.

- **2 Opponent Robot Cars — `lidar_race_node` ([`lidar_race_node.py`](../src/controllers/controllers/lidar_race_node.py) + [`lidar_race_core.py`](../src/controllers/controllers/lidar_race_core.py))**:
  Both additional F1Tenth racecars run our previous project's `lidar_race_node` (`RealLidarRaceCore` with `adaptive_pace=False`, `side_guard=True`, `max_speed=4.4 m/s`, `min_speed=2.4 m/s`) on isolated `/opp_scan{,2}`, `/opp_racecar{,2}/odom`, and `/opp_drive{,2}` topics with `enable_gui=False, enable_hud=False, enable_csv=False, stop_after_target_laps=False`.

---

## 2. Code Structure & 3-Robot URDF Simulation

| File | Role |
| :--- | :--- |
| [`src/controllers/controllers/main_overtake_core.py`](../src/controllers/controllers/main_overtake_core.py) | Dedicated pure-NumPy Follow-the-Gap + Side-Wall Guard overtaking core for the main car (`W4`: `cw=0.36`, `b=0.50`, `sg=0.48`) |
| [`src/controllers/controllers/main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py) | Main-car ROS 2 node: lap counter, lap timer, CSV logging, Tkinter telemetry GUI, RViz2 3D HUD (no sphere target), active cooldown stop after Lap 10 |
| [`src/controllers/controllers/lidar_race_core.py`](../src/controllers/controllers/lidar_race_core.py) | Previous project's `RealLidarRaceCore` + shared `apply_straightaway_drs()` and `side_guard` logic |
| [`src/controllers/controllers/lidar_race_node.py`](../src/controllers/controllers/lidar_race_node.py) | Previous project's ROS 2 node, parameterized (`scan_topic`, `odom_topic`, `drive_topic`, `robot_frame`) to drive the 2 opponent robots |
| [`src/controllers/controllers/ftg_core.py`](../src/controllers/controllers/ftg_core.py) | Core 7-stage Follow-the-Gap & Disparity-Extender engine |
| [`src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py`](../src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py) | F1Tenth Gym ROS 2 bridge generalized to **multi-agent URDF robot cars** with lockstep synchronization, `qos=1` queues, and `0.01 s`-aligned `sim_steps` timestamps |
| [`src/f1tenth_gym_ros/launch/ego_racecar.xacro`](../src/f1tenth_gym_ros/launch/ego_racecar.xacro), [`opp_racecar.xacro`](../src/f1tenth_gym_ros/launch/opp_racecar.xacro), [`opp_racecar2.xacro`](../src/f1tenth_gym_ros/launch/opp_racecar2.xacro) | Authentic `0.3302 × 0.2032 × 0.10 m` F1Tenth URDF racecar models (Blue Ego, Orange Opp 1, Green Opp 2; displayed with `Transient Local` QoS in [`gym_bridge.rviz`](../src/f1tenth_gym_ros/launch/gym_bridge.rviz)) |
| [`src/f1tenth_gym_ros/launch/challenge_launch.py`](../src/f1tenth_gym_ros/launch/challenge_launch.py) | Unified ROS 2 launch file for `mode:=static` (1 robot) and `mode:=dynamic` (3 robots @ `5 m`) + optional `ros2 bag record` |
| [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) & [`.yaml`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.yaml) | Exact user-edited Sakhir map (`2000×2000`, `0.05695 m/px`, origin `[-26.16613846019197, -46.60161969973893, 0.000000]`) with every obstacle, wavy line, and marker dot preserved intact |
| [`scripts/competition_sim.py`](../scripts/competition_sim.py) | Headless RK4 verifier with unwrapped centerline overtake tracking & all-agent collision check |
| [`scripts/render_video.py`](../scripts/render_video.py) | Renders `1280×720` H.264 evidence videos with oriented 4-wheel F1Tenth racecars, live lap counter, lap timer, and overtake HUD |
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

### Challenge 2 — Dynamic Obstacles (3 URDF Robots @ 5 m Spacing, Ego at Rear, 10 Laps)
```bash
./run_race.sh dynamic
# or directly:
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic opp_max_speed:=4.4 opp_min_speed:=2.4
```
Consecutive `5.0 m` starting formation anchored at the original Sakhir spawn `(30.78, -22.72, -2.635)` `+0.65 m` laterally into the clear lane (`stheta = -2.635 rad`, heading down the bottom-right straightaway):
- **Main Car (`ego_racecar`, Blue, `main_overtake_node`)**: `(31.0954, -23.2884)` *(rear of formation)*
- **Robot 1 (`opp_racecar`, Orange, `opp_lidar_1` / `lidar_race_node`)**: `(26.7234, -25.7144)` *(`5.0 m` ahead)*
- **Robot 2 (`opp_racecar2`, Green, `opp_lidar_2` / `lidar_race_node`)**: `(22.3514, -28.1404)` *(`10.0 m` ahead)*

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
python3 scripts/competition_sim.py --mode dynamic --laps 10 --num-opp 2 --csv data/final_project/challenge2_dynamic_laps.csv --log data/final_project/dynamic.pkl
python3 scripts/render_video.py data/final_project/static.pkl  videos/final_project_challenge1_static.mp4
python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4
```

---

## 4. Verified Results (`2026-11-30`, Exact User-Edited Sakhir Map)

### Summary Across Both Challenges

| Challenge | Environment | Laps | Collisions | Best Lap | Mean Lap | Total Time | Min Clearance | Artifacts |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **1. Static Obstacles** | Headless RK4 (`MainOvertakeCore`) | `10 / 10` | `0` | `65.270 s` *(Lap 5)* | `65.503 s` | `655.0 s` | `0.224 m` | [`challenge1_static_laps.csv`](../data/final_project/challenge1_static_laps.csv), [`static.pkl`](../data/final_project/static.pkl) |
| **1. Static Obstacles** | **Live ROS 2** (`main_overtake_node`) | `10 / 10` | **`0`** | **`64.710 s`** *(Lap 1)* | `65.403 s` | `654.030 s` | `0.237 m` | [`ros_challenge1_static_laps.csv`](../data/final_project/ros_challenge1_static_laps.csv), `f1tenth_run_01` *(gitignored)* |
| **2. Dynamic (3 Robots @ 5 m)** | Headless RK4 (`MainOvertakeCore` + `2× RealLidarRaceCore`) | `10 / 10` | **`0` (all 3 robots)** | `65.430 s` *(Lap 9)* | `69.456 s` | `694.6 s` | `0.233 m` | [`challenge2_dynamic_laps.csv`](../data/final_project/challenge2_dynamic_laps.csv), [`dynamic.pkl`](../data/final_project/dynamic.pkl) |
| **2. Dynamic (3 Robots @ 5 m)** | **Live ROS 2** (`main_overtake_node` + `2× lidar_race_node`) | `10 / 10` | **`0` (all 3 robots)** | **`65.350 s`** *(Lap 3)* | `69.332 s` | `693.320 s` | `0.233 m` | [`ros_challenge2_dynamic_laps.csv`](../data/final_project/ros_challenge2_dynamic_laps.csv), `f1tenth_run_02` *(gitignored)* |

### Challenge 1 — Live ROS 2 Lap-by-Lap Records (`ros_challenge1_static_laps.csv`)

| Lap | Lap Time (`s`) | Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) | Elapsed (`s`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **1 ★** | **`64.710`** | `431.15` | `11.00` | `0.254` | `64.710` |
| 2 | `65.440` | `437.15` | `11.00` | `0.237` | `130.150` |
| 3 | `65.470` | `437.14` | `11.00` | `0.300` | `195.620` |
| 4 | `65.380` | `437.15` | `11.00` | `0.284` | `261.000` |
| 5 | `65.490` | `437.19` | `11.00` | `0.259` | `326.490` |
| 6 | `65.430` | `437.16` | `11.00` | `0.240` | `391.920` |
| 7 | `65.600` | `437.10` | `10.99` | `0.240` | `457.520` |
| 8 | `65.380` | `437.16` | `11.00` | `0.258` | `522.900` |
| 9 | `65.440` | `437.16` | `11.00` | `0.243` | `588.340` |
| 10 | `65.690` | `437.19` | `11.00` | `0.240` | `654.030` |

### Challenge 2 — Live ROS 2 Lap-by-Lap Records (`ros_challenge2_dynamic_laps.csv`) & Verified Overtakes

In the 10-lap headless 3-car verification (`competition_sim.py --mode dynamic --num-opp 2`), unwrapped centerline arc-length tracking confirmed **8 clean overtakes with 0 collisions across all 3 robots** (`end_laps = [10.0, 6.72, 6.74]`):
- **First overtakes (Lap 1)**: Robot 1 at **`10.81 s`**, Robot 2 at **`33.51 s`**
- **Total clean passes across 10 laps**: `4` passes on Robot 1 (`10.81 s, 217.1 s, 423.6 s, 629.8 s`), `4` passes on Robot 2 (`33.51 s, 239.6 s, 445.6 s, 651.6 s`).
- In **live ROS 2** (`f1tenth_run_02`), all 3 nodes completed the full `693.320 s` simulation with **0 collisions and 0 emergency halts**: both opponents (`opp_lidar_1` best `102.15 s`, `opp_lidar_2` best `101.48 s`) stayed cruising at `4.40 m/s` through Lap 7 (~`76.67 s` and `77.45 s` into Lap 7 after 6 full laps) while ego completed 10 full laps.

| Lap | Lap Time (`s`) | Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) | Elapsed (`s`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `75.330` | `436.03` | `11.00` | `0.259` | `75.330` |
| 2 | `65.520` | `437.14` | `11.00` | `0.263` | `140.850` |
| **3 ★** | **`65.350`** | `437.20` | `11.00` | `0.235` | `206.200` |
| 4 | `75.140` | `441.30` | `11.00` | `0.233` | `281.340` |
| 5 | `65.470` | `437.16` | `10.99` | `0.258` | `346.810` |
| 6 | `65.580` | `437.15` | `11.00` | `0.244` | `412.390` |
| 7 | `74.770` | `441.29` | `10.98` | `0.260` | `487.160` |
| 8 | `65.420` | `437.18` | `10.99` | `0.284` | `552.580` |
| 9 | `65.610` | `437.12` | `10.98` | `0.236` | `618.190` |
| 10 | `75.130` | `441.57` | `10.99` | `0.255` | `693.320` |

### Rosbag & Video Deliverables (`ros2 bag info`, `ffprobe`)

| Artifact | Challenge | Format & Size | Duration | Details |
| :--- | :--- | :---: | :---: | :--- |
| `rosbags/final_project/f1tenth_run_01` *(local, gitignored)* | Static (1 URDF robot) | SQLite3 + `zstd` (`12` splits, `254.1 MiB`) | `671.60 s` | `498,174` msgs (`/scan` 65,553, `/drive` 65,499, `/ego_racecar/odom` 65,554, `/ego_robot_description` 1, `/lap_count` 10, `/lap_time` 10, `/best_lap_time` 10) |
| `rosbags/final_project/f1tenth_run_02` *(local, gitignored)* | Dynamic (3 URDF robots @ `5 m`) | SQLite3 + `zstd` (`35` splits, `812.8 MiB`) | `716.83 s` | `1,638,587` msgs (`/scan` 69,468, `/opp_scan{,2}` 69,469 each, `/drive` 69,428, `/opp_drive{,2}` 69,472 each, `/ego` & `/opp{,2}_robot_description` 1 each, `/lap_count` 10) |
| [`videos/final_project_challenge1_static.mp4`](../videos/final_project_challenge1_static.mp4) | Static Obstacles | `1280×720` H.264 (`1.7M`) | `131.05 s` | Oriented 4-wheel F1Tenth racecar + live lap counter & timer |
| [`videos/final_project_challenge2_dynamic.mp4`](../videos/final_project_challenge2_dynamic.mp4) | Dynamic (3 Robots @ `5 m`) | `1280×720` H.264 (`2.7M`) | `138.95 s` | All 3 oriented 4-wheel racecars + live overtake & lap HUD |

---

## 5. Deliverables & Oral Defense Quick Reference

### Deliverables Checklist
- **Handover & Fresh-PC Install Guide**: [`HANDOVER.md`](../HANDOVER.md)
- **Exact Edited Map**: [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) & [`.yaml`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.yaml)
- **Documentation**: this file (`docs/FINAL_PROJECT.md`), [`README.md`](../README.md), and [`rosbags/README.md`](../rosbags/README.md)
- **Lap Counter & Lap Timer**: [`main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py) + verified CSV/trajectory logs in [`data/final_project/`](../data/final_project/)
- **Video Renderer & Rosbag Runner**: [`scripts/render_video.py`](../scripts/render_video.py) (oriented 4-wheel F1Tenth racecars) & [`scripts/run_challenge.sh`](../scripts/run_challenge.sh)

### Oral Defense Quick Reference
1. **Why a dedicated `main_overtake_node` for the main car vs `lidar_race_node` for the opponents?**
   The 2 additional robots run our previous project's `lidar_race_node` (`RealLidarRaceCore` at `4.4 / 2.4 m/s`, `side_guard=True`), treating the main car as an obstacle from LiDAR alone. Meanwhile, `main_overtake_node` (`MainOvertakeCore`, `W4`) sets `car_width_safety = 0.36 m`, `bubble_radius = 0.50 m`, and `side_guard_dist = 0.48 m` so the ego car clears the narrowed `~0.85 m` inner V-hairpin throat without masking corner exits or pinching walls when passing slower robots side-by-side.
2. **Why did `gym_bridge.py` need lockstep multi-agent synchronization?**
   Benchmarking `f110_gym` on `Sakhir_map_edited_01` showed `env.step()` takes `0.36 ms/tick` for 1 agent vs `9.41 ms/tick` in multi-agent runs. On a fixed `10 ms` timer, `drive_timer_callback` starved `drive_callback` and stepped stale commands. Switching `gym_bridge` to lockstep mode (wait for fresh commands from all active controllers with `qos=1`, then step RK4 and publish scans/odoms/TFs with exact `10 ms`-aligned `sim_steps` timestamps) keeps live ROS 2 deterministic.
3. **Why did RViz2 RobotModel need `Transient Local` durability?**
   In ROS 2 Humble, `robot_state_publisher` publishes `/ego_robot_description`, `/opp_robot_description`, and `/opp2_robot_description` once at startup using `Transient Local` durability. Setting `Durability Policy: Transient Local` in [`gym_bridge.rviz`](../src/f1tenth_gym_ros/launch/gym_bridge.rviz) ensures RViz2 always receives and renders all 3 authentic URDF F1Tenth racecar models even if RViz2 finishes loading after `robot_state_publisher`.
4. **How are laps counted and overtaking verified?**
   `main_overtake_node` arms the start pose at `(31.0954, -23.2884, -2.635 rad)`, requires `dist > 8.0 m` and lap distance `> 150.0 m` to arm, and counts crossings within `gate_radius = 6.0 m` (`elapsed_lap > 20.0 s`, `distance > 280.0 m`, `yaw_diff < 1.3 rad`). In offline verification, `scripts/competition_sim.py` projects all 3 cars onto the closed Lap-1 centerline polyline and checks unwrapped arc length `prog[0] > prog[k] + 1.5 m` so weaving behind a lead car is never miscounted as an overtake.
