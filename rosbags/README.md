# 📦 F1Tenth_Multicar ROS 2 Rosbag Archive & Procedure

This directory stores the compressed ROS 2 Humble (`zstd`) rosbags for **Challenge 1 (Static Obstacles)**, **Solo Comparison (`lidar_race_node`)**, and **Challenge 2 (4-Car Dynamic Overtaking)** on **`Sakhir_map_edited_01`**.

---

## 📁 Included Challenge Rosbags

| Bag Directory | Run Details | Format & Size | Duration & Messages |
| :--- | :--- | :--- | :--- |
| [`rosbags/final_project/f1tenth_run_01/`](final_project/f1tenth_run_01/) | **Challenge 1 — Static Obstacles** (`main_overtake_node`, 10 laps, `0` collisions, Lap 1 `65.370 s`, best `65.000 s`, mean `65.200 s`) | SQLite3 + `zstd` (`13` splits, `253.5 MiB`, `20 MB/split`) | `669.96 s`, `496,440` msgs |
| [`rosbags/final_project/f1tenth_run_static_lidar/`](final_project/f1tenth_run_static_lidar/) | **Solo Comparison — `lidar_race_node`** (`T0`, 10 laps, `0` collisions, Lap 1 `56.960 s`, best `56.320 s`, mean `56.443 s`) | SQLite3 + `zstd` (`12` splits, `220.3 MiB`, `20 MB/split`) | `574.67 s`, `435,623` msgs |
| [`rosbags/final_project/f1tenth_run_02/`](final_project/f1tenth_run_02/) | **Challenge 2 — 4-Car Dynamic Overtaking** (`main_overtake_node` + 3× `lidar_race_node`, 10 laps, `0` collisions, Lap 1 `86.075 s`, best `65.110 s`, mean `69.139 s`) | SQLite3 + `zstd` (`23` splits, `313.1 MiB`, `<= 15 MB/split`) | `784.76 s`, `1,747,564` msgs (`69,189` lockstep packets/car) |

> In `f1tenth_run_02`, `/scan`, `/drive`, all 4 odometries, all 3 opponent `/opp_drive{,2,3}` commands, all 4 URDF `/robot_description`s, `/tf`, `/map`, and `/lap_*` topics are recorded while redundant `/opp_scan{,2,3}` raw arrays are omitted to keep each split under `16 MB`.

---

## 🛠️ Separated Commands (Self-Contained, Copy-Paste Ready)

### 1. Record Challenge 1 Rosbag (`f1tenth_run_01`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh static rosbags/final_project/f1tenth_run_01 true
```

### 2. Record Solo Comparison Rosbag (`f1tenth_run_static_lidar`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh static_lidar rosbags/final_project/f1tenth_run_static_lidar false
```

### 3. Record Challenge 2 Rosbag (`f1tenth_run_02`)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
```
*(Pass `false` instead of `true` for headless recording.)*

### 4. Inspect Challenge 1 Rosbag
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_01
```

### 5. Inspect Solo Comparison Rosbag
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_static_lidar
```

### 6. Inspect Challenge 2 Rosbag
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_02
```

### 7. Replay Rosbag in RViz2
**Terminal 1** — Start RViz2 *(add `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` on WSL2)*:
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash
rviz2 -d src/f1tenth_gym_ros/launch/gym_bridge.rviz
```
**Terminal 2** — Play back Challenge 2 at `0.5×` speed:
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag play rosbags/final_project/f1tenth_run_02 --rate 0.5
```

### 8. Reindex an Interrupted Bag (Only If Interrupted)
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
ros2 bag reindex rosbags/final_project/f1tenth_run_02 sqlite3
```
