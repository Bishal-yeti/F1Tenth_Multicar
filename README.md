# 🏎️ F1Tenth_Multicar — Multi-Car LiDAR Racing & Dynamic Overtaking (`Sakhir_map_edited_01`)

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-HUMBLE_%7C_FOXY_%7C_JAZZY-1e293b?style=for-the-badge&logo=ros&logoColor=white&labelColor=0f172a)
![Python 3.10](https://img.shields.io/badge/PYTHON-3.10_VERIFIED-2563eb?style=for-the-badge&logo=python&logoColor=white&labelColor=1e293b)
![4-Car Lockstep](https://img.shields.io/badge/MULTI--AGENT-4_URDF_CARS_LOCKSTEP-059669?style=for-the-badge&labelColor=1e293b)
![Zero Collisions](https://img.shields.io/badge/10--LAP_VALIDATION-0_COLLISIONS-16a34a?style=for-the-badge&labelColor=1e293b)
![9 Clean Overtakes](https://img.shields.io/badge/4--CAR_DYNAMIC-9_CLEAN_OVERTAKES-ea580c?style=for-the-badge&labelColor=1e293b)

- **Repository**: [`https://github.com/Bishal-yeti/F1Tenth_Multicar`](https://github.com/Bishal-yeti/F1Tenth_Multicar)
- **Competition Track**: **Unmodified Edited Sakhir GP (`Sakhir_map_edited_01`)**
- **Documentation**: [**`docs/FINAL_PROJECT.md`**](docs/FINAL_PROJECT.md) *(Technical Report & Lap Tables)* · [**`HANDOVER.md`**](HANDOVER.md) *(Manual Install & Fresh-PC Guide)* · [**`rosbags/README.md`**](rosbags/README.md) *(Rosbag Reference)*
- **Demo Videos**: [**Final_project_4 cars (YouTube)**](https://youtu.be/hxXCwtpu94Q) · [**closeup (YouTube)**](https://youtu.be/CBYlPpWP2nQ) · [**solo lap (YouTube)**](https://youtu.be/gJMBfR8s5f4) · [**`videos/solo_lap.mp4`**](videos/solo_lap.mp4)

---

## 🗺️ 1. Edited Competition Map (`Sakhir_map_edited_01`) & 4-Car Grid

Every user-drawn obstacle, narrow inner V-hairpin, wavy line, and marker dot on [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) (`2000×2000`, `0.05695 m/px`, origin `[-26.16613846019197, -46.60161969973893, 0.0]`) is preserved **100% unmodified**:

<p align="center">
  <img src="docs/sakhir_edited_map_overview.png" width="96%" alt="Edited Sakhir Map and 4-Car Starting Formation" />
  <br />
  <em>Left: Full unmodified <code>Sakhir_map_edited_01</code> circuit. Right: 4-car starting formation at <code>5.0 m</code> spacing (Main Ego car at rear, 3 opponent URDF robots ahead, shifted <code>+0.65 m</code> laterally into the clear lane).</em>
</p>

<details>
<summary><strong>🖼️ View raw unmodified map image (<code>src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png</code>)</strong></summary>
<p align="center">
  <img src="src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png" width="70%" alt="Raw Sakhir_map_edited_01.png" />
</p>
</details>

| Vehicle | URDF Color | Start Pose `(x, y, θ)` | Spacing | ROS 2 Node | Speed (`max` / `min`) | Parameters |
| :--- | :---: | :---: | :---: | :--- | :---: | :--- |
| **Main Car (`ego_racecar`)** | Blue | `(31.0954, -23.2884, -2.635)` | Rear (`0 m`) | `main_overtake_node` | **`11.0 / 3.2 m/s`** | `135°` FOV, `cw=0.36 m`, `bubble=0.44 m`, `side_guard=0.48 m` |
| **Opponent 1 (`opp_racecar`)** | Orange | `(26.7234, -25.7144, -2.635)` | `+5.0 m` | `opp_lidar_1` (`lidar_race_node`) | **`4.6 / 2.5 m/s`** | `RealLidarRaceCore` (`adaptive_pace=False`, `side_guard=True`) |
| **Opponent 2 (`opp_racecar2`)** | Green | `(22.3514, -28.1404, -2.635)` | `+10.0 m` | `opp_lidar_2` (`lidar_race_node`) | **`4.6 / 2.5 m/s`** | `RealLidarRaceCore` (`adaptive_pace=False`, `side_guard=True`) |
| **Opponent 3 (`opp_racecar3`)** | Purple | `(17.9794, -30.5664, -2.635)` | `+15.0 m` | `opp_lidar_3` (`lidar_race_node`) | **`4.6 / 2.5 m/s`** | `RealLidarRaceCore` (`adaptive_pace=False`, `side_guard=True`) |

---

## 🏆 2. Verified 10-Lap Results & Solo Controller Comparison

### 🎥 Demo Videos — `Final_project_4 cars`, `closeup` & `solo lap`
<table>
  <tr>
    <td align="center" width="33%">
      <a href="https://youtu.be/hxXCwtpu94Q">
        <img src="https://img.youtube.com/vi/hxXCwtpu94Q/hqdefault.jpg" width="100%" alt="Final_project_4 cars" />
      </a>
      <br />
      <strong><a href="https://youtu.be/hxXCwtpu94Q">▶️ Watch: Final_project_4 cars (YouTube)</a></strong>
    </td>
    <td align="center" width="33%">
      <a href="https://youtu.be/CBYlPpWP2nQ">
        <img src="https://img.youtube.com/vi/CBYlPpWP2nQ/hqdefault.jpg" width="100%" alt="closeup" />
      </a>
      <br />
      <strong><a href="https://youtu.be/CBYlPpWP2nQ">▶️ Watch: closeup (YouTube)</a></strong>
    </td>
    <td align="center" width="33%">
      <a href="https://youtu.be/gJMBfR8s5f4">
        <img src="https://img.youtube.com/vi/gJMBfR8s5f4/hqdefault.jpg" width="100%" alt="solo lap" />
      </a>
      <br />
      <strong><a href="https://youtu.be/gJMBfR8s5f4">▶️ Watch: solo lap (YouTube)</a></strong> · <strong><a href="videos/solo_lap.mp4">📥 MP4</a></strong>
    </td>
  </tr>
</table>

<p align="center">
  <img src="docs/multicar_dynamic_preview.gif" width="90%" alt="4-Car Dynamic Overtaking Preview" />
  <br />
  <em>4-Car Dynamic Challenge preview on <code>Sakhir_map_edited_01</code> — true-to-scale <code>0.58 m × 0.31 m</code> 4-wheel F1Tenth cars + <code>12 m × 12 m</code> 1:1 Ego Follow-Cam inset.</em>
</p>

<p align="center">
  <img src="docs/multicar_results_overview.png" width="96%" alt="Verified 10-Lap Live ROS 2 Results and Controller Comparison" />
  <br />
  <em>Left: Live ROS 2 10-lap comparison across Solo <code>lidar_race_node</code>, Challenge 1 Static (<code>main_overtake_node</code>), and Challenge 2 Dynamic (4-car overtaking). Right: Lap 1 Ego trajectory with clean overtake locations (Opp 1 @ 10.7 s, Opp 2 @ 32.6 s, Opp 3 @ 73.1 s).</em>
</p>

| Run / Mode | Environment & Controller | Laps | Collisions | Lap 1 (Standing) | Best Lap | Mean Lap | Total Time | Min Clear. | Data, Rosbag & Video |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **Solo Comparison** | **Live ROS 2** (`lidar_race_node`, T0 `16.2/4.2`) | `10 / 10` | `0` | `56.960 s` | `56.320 s` *(Lap 5)* | `56.443 s` | `564.430 s` | `0.227 m` | [`ros_solo_lidar_race_laps.csv`](data/final_project/ros_solo_lidar_race_laps.csv), [`f1tenth_run_static_lidar`](rosbags/final_project/f1tenth_run_static_lidar/), [solo lap](https://youtu.be/gJMBfR8s5f4), [`solo_lap.mp4`](videos/solo_lap.mp4) |
| **1. Static Obstacles** | **Live ROS 2** (`main_overtake_node`, `11.0/3.2`) | `10 / 10` | `0` | `65.370 s` | `65.000 s` *(Lap 9)* | `65.200 s` | `652.000 s` | `0.251 m` | [`ros_challenge1_static_laps.csv`](data/final_project/ros_challenge1_static_laps.csv), [`f1tenth_run_01`](rosbags/final_project/f1tenth_run_01/), [`challenge1_static.mp4`](videos/final_project_challenge1_static.mp4) |
| **1. Static Obstacles** | Headless RK4 (`MainOvertakeCore`) | `10 / 10` | `0` | `65.910 s` | `65.320 s` *(Lap 6)* | `65.495 s` | `654.9 s` | `0.262 m` | [`challenge1_static_laps.csv`](data/final_project/challenge1_static_laps.csv), [`static.pkl`](data/final_project/static.pkl) |
| **2. Dynamic (4 Cars)** | **Live ROS 2** (`main_overtake_node` + 3× Opp) | `10 / 10` | **`0` (all 4)** | `86.075 s` | `65.110 s` *(Laps 3, 6)* | `69.139 s` | `691.385 s` | `0.243 m` | [`ros_challenge2_dynamic_laps.csv`](data/final_project/ros_challenge2_dynamic_laps.csv), [`f1tenth_run_02`](rosbags/final_project/f1tenth_run_02/), [Final_project_4 cars](https://youtu.be/hxXCwtpu94Q), [`challenge2_dynamic.mp4`](videos/final_project_challenge2_dynamic.mp4) |
| **2. Dynamic (4 Cars)** | Headless RK4 (`MainOvertakeCore` + 3× Opp) | `10 / 10` | **`0` (all 4)** | `85.950 s` | `65.380 s` *(Lap 6)* | `69.630 s` | `696.3 s` | `0.241 m` | [`challenge2_dynamic_laps.csv`](data/final_project/challenge2_dynamic_laps.csv), [`dynamic.pkl`](data/final_project/dynamic.pkl), **`9` overtakes** |

> **Solo Comparison Note**: On an empty track, `lidar_race_node` averages **`56.443 s`** per lap (`8.76 s/lap` faster than `main_overtake_node`'s `65.200 s`) because its `T0` pace uses higher straight (`16.20 m/s`) and cornering (`4.20 m/s`, `a_lat=9.0`) limits. In 4-car traffic, `main_overtake_node` uses `11.0/3.2 m/s`, a `0.44 m` safety bubble, a `0.48 m` side-wall guard, and a 2-circle pure-LiDAR kinematic arc speed shield specifically to clear the narrow inner V-hairpin and pass slower robots side-by-side (`9` clean overtakes, `0` collisions).

> All laps trigger strictly on a signed forward **start/finish plane crossing** (`prev_s < 0 <= s` within `±6.0 m` laterally), so every lap measures the full `~437–438.7 m` circuit and Lap 1 reflects a true `0 m/s` standing start.

---

## ⌨️ 3. Commands (Copy-Paste Ready Per Function)

### Setup & Build (One Time)
```bash
git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git
cd F1Tenth_Multicar
./setup_f1tenth.sh
```
*(For manual installation steps instead of `./setup_f1tenth.sh`, see [`HANDOVER.md`](HANDOVER.md).)*

### Run Challenge 1 — Solo Static Obstacles (`main_overtake_node`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static
```
*(Add `gui:=false` for headless mode, or run `cd ~/F1Tenth_Multicar && ./run_race.sh static`.)*

### Run Solo Comparison — `lidar_race_node` on Edited Track
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static_lidar
```
*(Add `gui:=false` for headless mode, or run `cd ~/F1Tenth_Multicar && ./run_race.sh static_lidar`.)*

### Run Challenge 2 — 4-Car Dynamic Overtaking
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic
```
*(Add `gui:=false` for headless mode, or run `cd ~/F1Tenth_Multicar && ./run_race.sh dynamic`.)*

### Changing Car Speeds (Opponents & Main Car)
- **Opponent Cars (one-off at launch — no rebuild needed)**:
  ```bash
  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic opp_max_speed:=6.0 opp_min_speed:=3.0
  # Or with the recording script:
  OPP_MAX_SPEED=6.0 OPP_MIN_SPEED=3.0 ./scripts/run_challenge.sh dynamic
  ```
- **Opponent Cars (permanent default)**: edit `opp_max_speed` (`4.6`) and `opp_min_speed` (`2.5`) in [`src/f1tenth_gym_ros/launch/challenge_launch.py`](src/f1tenth_gym_ros/launch/challenge_launch.py#L219-L220) (and [`scripts/run_challenge.sh`](scripts/run_challenge.sh#L33-L34)).
- **Main Car (`main_overtake_node`)**: edit `max_speed` (`11.0`) and `min_speed` (`3.2`) in [`src/controllers/controllers/main_overtake_core.py`](src/controllers/controllers/main_overtake_core.py#L32-L33) (or pass them in `parameters=[{...}]` inside [`challenge_launch.py`](src/f1tenth_gym_ros/launch/challenge_launch.py)). Because the workspace uses `--symlink-install`, Python edits take effect immediately without `colcon build`.

### Record Challenge 1 Rosbag (`f1tenth_run_01`, 10 Laps)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh static rosbags/final_project/f1tenth_run_01 true
```

### Record Solo Comparison Rosbag (`f1tenth_run_static_lidar`, 10 Laps)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh static_lidar rosbags/final_project/f1tenth_run_static_lidar false
```

### Record Challenge 2 Rosbag (`f1tenth_run_02`, 10 Laps)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
```
*(Pass `false` instead of `true` to record faster in headless mode.)*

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

### Replay a Rosbag in RViz2
Run RViz2 in **Terminal 1**:
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d src/f1tenth_gym_ros/launch/gym_bridge.rviz
```
Play the bag in **Terminal 2**:
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag play rosbags/final_project/f1tenth_run_02 --rate 0.5
```

### Monitor Live Lap Telemetry (Second Terminal During a Run)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /race_telemetry
```

> Each GUI launch opens RViz2 plus the fixed **Multi-Car Live Telemetry & Lap Monitor** window (`race_monitor_node.py`) showing live speeds and lap-wise records for all active cars (`Save CSV` writes `data/final_project/ros_multicar_all_cars_laps.csv`) while keeping the terminal clean.

> See [`docs/FINAL_PROJECT.md`](docs/FINAL_PROJECT.md) for headless RK4 verification (`scripts/competition_sim.py`), MP4 video rendering (`scripts/render_video.py`), and complete lap-by-lap tables.

---

## 📂 4. Repository Structure

```text
F1Tenth_Multicar/
├── README.md                                # Project overview, edited map, comparison & separated commands
├── HANDOVER.md                              # Fresh-PC automated & manual installation guide
├── setup_f1tenth.sh                         # One-command installer, builder & live RK4 smoke tester
├── run_race.sh                              # Launcher (static / static_lidar / dynamic / bench / guide)
├── data/final_project/                      # Verified 10-lap CSVs & .pkl trajectory logs
├── docs/                                    # Technical report (FINAL_PROJECT.md), overview figures & GIF
├── rosbags/
│   ├── README.md                            # Rosbag archive table & record/replay instructions
│   └── final_project/
│       ├── f1tenth_run_01/                  # Challenge 1 10-lap live ROS 2 zstd bag (13 splits, 253.5 MiB)
│       ├── f1tenth_run_static_lidar/        # Solo lidar_race_node 10-lap zstd bag (12 splits, 220.3 MiB)
│       └── f1tenth_run_02/                  # Challenge 2 4-car 10-lap live ROS 2 zstd bag (23 splits, 313.1 MiB)
├── scripts/
│   ├── run_challenge.sh                     # Automated 10-lap live ROS 2 runner & zstd bag recorder
│   ├── competition_sim.py                   # Headless RK4 10-lap verifier & overtake counter
│   └── render_video.py                      # 1280x720 H.264 1:1 scale MP4 video renderer
├── videos/
│   ├── solo_lap.mp4                         # solo lap live run video (YouTube: https://youtu.be/gJMBfR8s5f4)
│   ├── final_project_challenge1_static.mp4  # Challenge 1 10-lap evidence video (3.6M)
│   └── final_project_challenge2_dynamic.mp4 # Challenge 2 4-car 10-lap evidence video (4.7M; YouTube: https://youtu.be/hxXCwtpu94Q)
└── src/
    ├── controllers/controllers/             # main_overtake_{core,node}.py, lidar_race_{core,node}.py, race_monitor_node.py, ftg_core.py
    └── f1tenth_gym_ros/                     # gym_bridge.py, challenge_launch.py, URDF xacros, gym_bridge.rviz, Sakhir_map_edited_01
```
