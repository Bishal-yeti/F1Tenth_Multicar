# Final Project — Reactive Follow-the-Gap Competition (`Sakhir_map_edited_01`)

This report documents the controller architecture, separated execution commands, and verified 10-lap live ROS 2 and headless RK4 results for **`F1Tenth_Multicar`** on **`Sakhir_map_edited_01`** ([`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png)).

> 🚀 **Fresh-PC Automated & Manual Setup Guide**: [`HANDOVER.md`](../HANDOVER.md)

---

## 1. Reactive Controller Approach

Every vehicle drives purely from real-time 2D LiDAR scans (`1080` beams over `270°`, `4.7 rad` FOV, zero map oracle or inter-agent communication during control):

- **Main (Ego) Car — `main_overtake_node` ([`main_overtake_core.py`](../src/controllers/controllers/main_overtake_core.py) + [`main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py))**:
  1. **Scan Pre-processing**: Clip invalid/`inf` returns to `30.0 m`, apply a 5-beam moving-average smoother, and crop to the forward `135°` cone (`fov_angle_deg = 135.0`).
  2. **Disparity Extender**: Detect depth jumps `> 0.32 m` and extend the nearer range symmetrically by `car_width_safety = 0.36 m` so the car clears the narrowed `~0.85 m` inner V-hairpin throat cleanly in 4-car traffic.
  3. **Follow-the-Gap (`mode='ftg_pd'`)**: Zero a `bubble_radius = 0.44 m` bubble around the closest obstacle so passing slower robots on curves does not mask the corner-exit opening, then select the deepest smoothed ray (`best_point_conv_size = 80`, `use_weighted_center = 0.08`, `gap_depth_weight = 0.18`).
  4. **Close-Range Side-Wall Guard (`side_guard_dist = 0.48 m`)**: Monitors left (`+15°..+85°`), right (`-85°..-15°`), and nose (`±15°`) sectors to prevent pinching walls when passing side-by-side.
  5. **Kinematics Speed & PD Steering**: `steer_gain = 0.76`, `steer_deriv_gain = 0.15`, `steer_smoothing = 0.10`, `min_speed = 3.2 m/s`, `max_speed = 11.0 m/s`, `a_brake = 6.2 m/s²`, `a_lat_max = 7.5 m/s²`, `safety_margin = 1.75 m`, plus straightaway DRS.
  6. **2-Circle Pure-LiDAR Kinematic Arc Speed Shield (`ftg_core.py`)**: Evaluates 2-circle footprints over forward arc rollouts (`shield_r_safe = 0.21 m` on Ego, `0.22 m` on dynamic opponents, `shield_steer_enable = False`, `max_bubble_angle = 0.58 rad`, `hairpin_lock_mode = 'depth_gated'`) to clamp speed before obstacle/pinch contact without triggering steering-override U-turns.

- **3 Opponent Robot Cars & Solo Baseline — `lidar_race_node` ([`lidar_race_node.py`](../src/controllers/controllers/lidar_race_node.py) + [`lidar_race_core.py`](../src/controllers/controllers/lidar_race_core.py))**:
  - In **Dynamic (`mode:=dynamic`)**, 3 opponent URDF cars run `lidar_race_node` with `adaptive_pace=False`, `side_guard=True`, `max_speed=4.6 m/s`, and `min_speed=2.5 m/s` on `/opp_scan{,2,3}`, `/opp_racecar{,2,3}/odom`, and `/opp_drive{,2,3}`.
  - In **Solo Comparison (`mode:=static_lidar`)**, a single URDF car runs `lidar_race_node` at its default adaptive `T0` pace (`16.20 / 4.20 m/s`, `a_lat_max = 9.00`) on `Sakhir_map_edited_01` for a direct solo speed benchmark against `main_overtake_node`.

> **Signed Start/Finish Plane Crossing (`main_overtake_node.py` & `lidar_race_node.py`)**: Both nodes arm the start pose `(x0, y0, yaw0)` from the first `/ego_racecar/odom` message (`(31.0954, -23.2884, -2.635 rad)`), require `dist > 8.0 m` and `lap_distance > 150.0 m`, and increment `/lap_count` strictly when crossing the forward start plane (`prev_s < 0.0 <= s_along`, lateral offset `< 6.0 m`, `elapsed_lap > 20.0 s`, `distance > 280.0 m`, `yaw_diff < 1.3 rad`). Every lap therefore measures the full track distance (`~437.0 m` for `main_overtake_node`, `~438.7 m` for `lidar_race_node`) with a physically slower standing-start Lap 1.

---

## 2. Code Structure & 4-Robot URDF Simulation

| File | Role |
| :--- | :--- |
| [`src/controllers/controllers/main_overtake_core.py`](../src/controllers/controllers/main_overtake_core.py) | Reactive Follow-the-Gap + Side-Wall Guard overtaking core (`11.0/3.2 m/s`, `cw=0.36 m`, `bubble=0.44 m`) |
| [`src/controllers/controllers/main_overtake_node.py`](../src/controllers/controllers/main_overtake_node.py) | Main-car ROS 2 node: `odom_sub` before `scan_sub`, plane-crossing lap timer, CSV logging, GUI, RViz2 HUD, active cooldown halt |
| [`src/controllers/controllers/lidar_race_core.py`](../src/controllers/controllers/lidar_race_core.py) | `RealLidarRaceCore` (`T0..T9` pace trims + straightaway DRS + optional `side_guard`) |
| [`src/controllers/controllers/lidar_race_node.py`](../src/controllers/controllers/lidar_race_node.py) | Parameterized ROS 2 controller used for both solo comparison (`mode:=static_lidar`) and the 3 dynamic opponent cars |
| [`src/controllers/controllers/ftg_core.py`](../src/controllers/controllers/ftg_core.py) | Core Follow-the-Gap & Disparity-Extender engine |
| [`src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py`](../src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py) | Lockstep 1–4 agent bridge with startup sync barrier, `qos=1` drive queues, `odoms`-before-`scans`, `300 ms` watchdog |
| [`src/f1tenth_gym_ros/launch/challenge_launch.py`](../src/f1tenth_gym_ros/launch/challenge_launch.py) | Launcher supporting `mode:=static`, `mode:=static_lidar`, and `mode:=dynamic` (+ optional `zstd` bag recording) |
| [`src/f1tenth_gym_ros/launch/gym_bridge.rviz`](../src/f1tenth_gym_ros/launch/gym_bridge.rviz) | RViz2 layout with `Transient Local` durability on all 4 URDF `RobotModel` displays + 3D HUD |
| [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) & [`.yaml`](../src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.yaml) | Unmodified user-edited Sakhir map (`2000×2000`, `0.05695 m/px`) |
| [`scripts/competition_sim.py`](../scripts/competition_sim.py) | Headless RK4 10-lap verifier with unwrapped centerline overtake counter |
| [`scripts/render_video.py`](../scripts/render_video.py) | `1280×720` H.264 MP4 renderer with `0.58 × 0.31 m` 4-wheel racecars + `12 × 12 m` Follow-Cam |
| [`scripts/run_challenge.sh`](../scripts/run_challenge.sh) | End-to-end 10-lap live ROS 2 runner + `zstd` rosbag recorder |

---

## 3. Separated Commands (Self-Contained, Copy-Paste Ready)

### Build Once
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Challenge 1 — Solo Static Obstacles (`main_overtake_node`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static
```

### Solo Comparison — `lidar_race_node` on Edited Track
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static_lidar
```

### Challenge 2 — 4-Car Dynamic Overtaking (`main_overtake_node` + 3× `lidar_race_node`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic
```

### Record Challenge 1 Rosbag (`f1tenth_run_01`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh static rosbags/final_project/f1tenth_run_01 true
```

### Record Solo Comparison Rosbag (`f1tenth_run_static_lidar`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh static_lidar rosbags/final_project/f1tenth_run_static_lidar false
```

### Record Challenge 2 Rosbag (`f1tenth_run_02`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
```
*(Replace `true` with `false` for headless recording.)*

### Inspect Challenge 1 Rosbag
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_01
```

### Inspect Solo Comparison Rosbag
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_static_lidar
```

### Inspect Challenge 2 Rosbag
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_02
```

### Replay Rosbag in RViz2 (2 Terminals)
**Terminal 1 (RViz2)**:
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d src/f1tenth_gym_ros/launch/gym_bridge.rviz
```
**Terminal 2 (Playback)**:
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag play rosbags/final_project/f1tenth_run_02 --rate 0.5
```

### Headless RK4 Simulation (Static)
```bash
cd ~/F1Tenth_Multicar
python3 scripts/competition_sim.py --mode static --laps 10 --csv data/final_project/challenge1_static_laps.csv --log data/final_project/static.pkl
```

### Headless RK4 Simulation (Dynamic 4-Car)
```bash
cd ~/F1Tenth_Multicar
python3 scripts/competition_sim.py --mode dynamic --laps 10 --num-opp 3 --csv data/final_project/challenge2_dynamic_laps.csv --log data/final_project/dynamic.pkl
```

### Render Challenge 1 MP4 Video
```bash
cd ~/F1Tenth_Multicar
python3 scripts/render_video.py data/final_project/static.pkl videos/final_project_challenge1_static.mp4
```

### Render Challenge 2 MP4 Video
```bash
cd ~/F1Tenth_Multicar
python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4
```

---

## 4. Verified Results (`Sakhir_map_edited_01`)

### Summary Comparison Across Modes

| Mode / Challenge | Environment & Controller | Laps | Collisions | Lap 1 (`0 m/s` Start) | Best Lap | Mean Lap | Total Time | Min Clear. | Artifacts |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **Solo Comparison** | **Live ROS 2** (`lidar_race_node`, T0 `16.2/4.2`) | `10 / 10` | `0` | `56.960 s` | `56.320 s` *(Lap 5)* | `56.443 s` | `564.430 s` | `0.227 m` | [`ros_solo_lidar_race_laps.csv`](../data/final_project/ros_solo_lidar_race_laps.csv), [`f1tenth_run_static_lidar`](../rosbags/final_project/f1tenth_run_static_lidar/), [solo lap (YouTube)](https://youtu.be/gJMBfR8s5f4), [`solo_lap.mp4`](../videos/solo_lap.mp4) |
| **1. Static Obstacles** | **Live ROS 2** (`main_overtake_node`, `11.0/3.2`) | `10 / 10` | **`0`** | `65.370 s` | **`65.000 s`** *(Lap 9)* | `65.200 s` | `652.000 s` | `0.251 m` | [`ros_challenge1_static_laps.csv`](../data/final_project/ros_challenge1_static_laps.csv), [`f1tenth_run_01`](../rosbags/final_project/f1tenth_run_01/) |
| **1. Static Obstacles** | Headless RK4 (`MainOvertakeCore`) | `10 / 10` | `0` | `65.910 s` | `65.320 s` *(Lap 6)* | `65.495 s` | `654.9 s` | `0.262 m` | [`challenge1_static_laps.csv`](../data/final_project/challenge1_static_laps.csv), [`static.pkl`](../data/final_project/static.pkl) |
| **2. Dynamic (4 Cars @ 5 m)** | **Live ROS 2** (`main_overtake_node` + 3× `lidar_race_node`) | `10 / 10` | **`0` (all 4)** | `86.075 s` | **`65.110 s`** *(Laps 3, 6)* | `69.139 s` | `691.385 s` | `0.243 m` | [`ros_challenge2_dynamic_laps.csv`](../data/final_project/ros_challenge2_dynamic_laps.csv), [`f1tenth_run_02`](../rosbags/final_project/f1tenth_run_02/), [Final_project_4 cars (YouTube)](https://youtu.be/hxXCwtpu94Q) |
| **2. Dynamic (4 Cars @ 5 m)** | Headless RK4 (`MainOvertakeCore` + 3× `RealLidarRaceCore`) | `10 / 10` | **`0` (all 4)** | `85.950 s` | `65.380 s` *(Lap 6)* | `69.630 s` | `696.3 s` | `0.241 m` | [`challenge2_dynamic_laps.csv`](../data/final_project/challenge2_dynamic_laps.csv), [`dynamic.pkl`](../data/final_project/dynamic.pkl), **`9` overtakes** |

### Challenge 1 — Live ROS 2 Static Obstacles (`main_overtake_node`, `ros_challenge1_static_laps.csv`)

| Lap | Lap Time (`s`) | Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) | Elapsed (`s`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `65.370` | `437.01` | `11.00` | `0.291` | `65.370` |
| 2 | `65.230` | `437.05` | `11.00` | `0.251` | `130.600` |
| 3 | `65.300` | `437.05` | `11.00` | `0.296` | `195.900` |
| 4 | `65.320` | `437.05` | `11.00` | `0.301` | `261.220` |
| 5 | `65.080` | `436.99` | `11.00` | `0.266` | `326.300` |
| 6 | `65.170` | `437.01` | `11.00` | `0.289` | `391.470` |
| 7 | `65.140` | `436.99` | `11.00` | `0.266` | `456.610` |
| 8 | `65.210` | `437.06` | `10.99` | `0.285` | `521.820` |
| **9 ★** | **`65.000`** | `437.01` | `11.00` | `0.284` | `586.820` |
| 10 | `65.180` | `437.06` | `11.00` | `0.289` | `652.000` |

### Solo Comparison — Live ROS 2 `lidar_race_node` (`ros_solo_lidar_race_laps.csv`)

| Lap | Trim | Lap Time (`s`) | Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) | Elapsed (`s`) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `T0` | `56.960` | `438.68` | `13.45` | `0.267` | `56.960` |
| 2 | `T0` | `56.380` | `438.65` | `13.70` | `0.275` | `113.340` |
| 3 | `T0` | `56.370` | `438.67` | `13.64` | `0.280` | `169.710` |
| 4 | `T0` | `56.480` | `438.64` | `13.67` | `0.287` | `226.190` |
| **5 ★** | `T0` | **`56.320`** | `438.58` | `13.83` | `0.271` | `282.510` |
| 6 | `T0` | `56.390` | `438.65` | `13.69` | `0.265` | `338.900` |
| 7 | `T0` | `56.340` | `438.80` | `13.74` | `0.234` | `395.240` |
| 8 | `T0` | `56.380` | `438.57` | `13.45` | `0.275` | `451.620` |
| 9 | `T0` | `56.400` | `438.75` | `13.68` | `0.279` | `508.020` |
| 10 | `T0` | `56.410` | `438.77` | `13.90` | `0.227` | `564.430` |

### Challenge 2 — Live ROS 2 4-Car Dynamic Overtaking (`ros_challenge2_dynamic_laps.csv`)

In the 10-lap headless 4-car verification (`competition_sim.py --mode dynamic --num-opp 3`), unwrapped centerline tracking confirmed **9 clean overtakes with 0 collisions across all 4 robots** (`end_laps = [10.0, 6.99, 6.99, 7.0]`):
- **First overtakes (Lap 1)**: Robot 1 at **`10.71 s`**, Robot 2 at **`32.61 s`**, Robot 3 at **`73.11 s`**
- **Total clean passes**: `3` passes on Robot 1 (`10.71 s, 275.9 s, 480.6 s`), `3` passes on Robot 2 (`32.61 s, 285.1 s, 495.9 s`), `3` passes on Robot 3 (`73.11 s, 296.0 s, 502.3 s`).
- In **live ROS 2** (`f1tenth_run_02`), all 4 controllers ran in lockstep (`69,189` synchronized packets/car) across the entire `691.385 s` race with **0 collisions**.

| Lap | Lap Time (`s`) | Distance (`m`) | Peak Speed (`m/s`) | Min Clearance (`m`) | Elapsed (`s`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | `86.075` | `448.52` | `10.99` | `0.250` | `86.075` |
| 2 | `65.160` | `437.07` | `11.00` | `0.268` | `151.235` |
| **3 ★** | **`65.110`** | `437.00` | `11.00` | `0.283` | `216.345` |
| 4 | `74.320` | `444.48` | `10.99` | `0.243` | `290.665` |
| 5 | `65.270` | `436.99` | `11.00` | `0.259` | `355.935` |
| **6 ★** | **`65.110`** | `437.03` | `10.99` | `0.300` | `421.045` |
| 7 | `70.590` | `439.55` | `10.96` | `0.270` | `491.635` |
| 8 | `65.390` | `437.04` | `11.00` | `0.277` | `557.025` |
| 9 | `65.300` | `437.04` | `11.00` | `0.256` | `622.325` |
| 10 | `69.060` | `439.21` | `11.00` | `0.301` | `691.385` |

### Rosbag & Video Deliverables (`ros2 bag info`, `ffprobe`)

| Artifact | Challenge | Format & Size | Duration | Details |
| :--- | :--- | :---: | :---: | :--- |
| [`rosbags/final_project/f1tenth_run_01/`](../rosbags/final_project/f1tenth_run_01/) | Static (1 URDF robot) | SQLite3 + `zstd` (`13` splits, `253.5 MiB`) | `669.96 s` | `496,440` msgs (`/scan` `65,317`, `/drive` `65,273`, `/ego_racecar/odom` `65,317`, `/ego_robot_description` `1`, `/lap_count` `10`, `/lap_time` `10`, `/best_lap_time` `10`) |
| [`rosbags/final_project/f1tenth_run_static_lidar/`](../rosbags/final_project/f1tenth_run_static_lidar/) | Solo `lidar_race_node` (1 URDF robot) | SQLite3 + `zstd` (`12` splits, `220.3 MiB`) | `574.67 s` | `435,623` msgs (`/scan` `56,714`, `/drive` `56,521`, `/ego_racecar/odom` `56,714`, `/ego_robot_description` `1`, `/lap_count` `10`, `/lap_time` `10`, `/best_lap_time` `10`) |
| [`rosbags/final_project/f1tenth_run_02/`](../rosbags/final_project/f1tenth_run_02/) | Dynamic (4 URDF robots @ `5 m`) | SQLite3 + `zstd` (`23` splits, `313.1 MiB`) | `784.76 s` | `1,747,564` msgs (`/scan`, `/ego_racecar/odom`, `/opp_racecar{,2,3}/odom`, `/opp_drive{,2,3}` `69,189` each, all 4 URDF descriptions `1` each, `/lap_count` `10`, `/tf` `1,105,125`) |
| [`videos/final_project_challenge1_static.mp4`](../videos/final_project_challenge1_static.mp4) | Static Obstacles | `1280×720` H.264 (`3.6M`) | `130.40 s` | True-to-scale `0.58 × 0.31 m` 4-wheel racecar + `12 × 12 m` Follow-Cam |
| [`videos/final_project_challenge2_dynamic.mp4`](../videos/final_project_challenge2_dynamic.mp4) | Dynamic (4 Robots @ `5 m`) | `1280×720` H.264 (`4.7M`) | `138.65 s` | All 4 true-to-scale `0.58 × 0.31 m` racecars + `12 × 12 m` Follow-Cam |
| [solo lap](../videos/solo_lap.mp4) ([YouTube](https://youtu.be/gJMBfR8s5f4)) | Solo Lap (`Sakhir_map_edited_01`) | `640×360` H.264 (`6.1M`) | `225.42 s` | Live recorded solo lap run on edited Sakhir map |
| [Final_project_4 cars (YouTube)](https://youtu.be/hxXCwtpu94Q) | Dynamic (4 Robots @ `5 m`) | YouTube Video | — | Live recorded 4-car dynamic overtaking run on edited Sakhir map |
| [closeup (YouTube)](https://youtu.be/CBYlPpWP2nQ) | Dynamic (Closeup) | YouTube Video | — | Closeup view of live 4-car dynamic overtaking run |
