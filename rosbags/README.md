# 📦 F1Tenth_Multicar ROS 2 Rosbag Archive & Procedure

This directory documents the ROS 2 Humble (`zstd`-compressed) rosbags for **Challenge 1 (Static Obstacles)** and **Challenge 2 (4-Car Dynamic Overtaking)** on **`Sakhir_map_edited_01`**.

---

## 📁 Challenge Rosbags

| Bag Directory | Challenge / Track | Format & Size | Duration & Messages | Included / How to Record |
| :--- | :--- | :--- | :--- | :--- |
| [`rosbags/final_project/f1tenth_run_01/`](final_project/f1tenth_run_01/) | **Challenge 1 — Static Obstacles** (`Sakhir_map_edited_01`, 1 URDF car, 10 laps, `0` collisions, best `64.320 s`, mean `65.095 s`) | SQLite3 + `zstd` (`13` splits, `253.5 MiB`, `<= 20 MB/split`) | `662.90 s`, `496,044` msgs | Included in repo (`./scripts/run_challenge.sh static rosbags/final_project/f1tenth_run_01 false`) |
| [`rosbags/final_project/f1tenth_run_02/`](final_project/f1tenth_run_02/) | **Challenge 2 — 4-Car Dynamic Overtaking** (`Sakhir_map_edited_01`, 4 URDF cars @ 5 m spacing, `main_overtake_node` + 3× `lidar_race_node`, 10 laps, `0` collisions, best `65.080 s`) | SQLite3 + `zstd` (`23` splits, `312.9 MiB`, `<= 15 MB/split`) | `857.63 s`, `1,728,087` msgs (`69,115` lockstep packets/car) | Included in repo (`./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 false`) |

> All `.db3.zstd` split files are compressed under `21 MB` per chunk so both 10-lap ROS 2 bags live directly in `F1Tenth_Multicar` (decompressed `.db3` runtime scratch files remain `.gitignore`d). In Challenge 2 (`f1tenth_run_02`), `/scan`, all 4 odometries, all 4 `/drive` + `/opp_drive{,2,3}` commands, all 4 URDF `/robot_description`s, `/tf`, `/map`, and `/lap_*` topics are recorded while redundant `/opp_scan{,2,3}` raw arrays are omitted to keep the bag compact and RViz2-playable.

---

## 🛠️ Complete Rosbag Procedure (Record, Inspect & Replay)

### 1. Prerequisites
```bash
cd ~/F1Tenth_Multicar
source /opt/ros/humble/setup.bash
source install/setup.bash

# Install zstd compression plugin if missing:
sudo apt update && sudo apt install -y ros-humble-rosbag2-compression-zstd
```

### 2. Record a Challenge Rosbag
**Automated (launches challenge, records all topics with `zstd`, stops cleanly after Lap 10):**
```bash
./scripts/run_challenge.sh static  rosbags/final_project/f1tenth_run_01 true
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
```
*(Pass `false` as the 3rd argument for headless mode.)*

**Manual (2 terminals):**
```bash
# Terminal 1: Launch Challenge 2 (4-Car Dynamic)
ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic opp_max_speed:=4.6 opp_min_speed:=2.5

# Terminal 2: Record all topics with zstd splits (<45 MB per file)
mkdir -p rosbags/final_project
ros2 bag record -a -o rosbags/final_project/f1tenth_run_02 \
  --compression-mode file --compression-format zstd --max-bag-size 45000000
# Press Ctrl+C once Lap 10 completes and wait for "Recording stopped"
```

### 3. Inspect a Rosbag
```bash
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/final_project/f1tenth_run_01
ros2 bag info rosbags/final_project/f1tenth_run_02
```

### 4. Replay in Terminal or RViz2
```bash
# Terminal 1 (Visual playback in RViz2 — add LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe on WSL2):
source /opt/ros/humble/setup.bash && source install/setup.bash
rviz2 -d src/f1tenth_gym_ros/launch/gym_bridge.rviz

# Terminal 2 (Play back at normal or half speed):
source /opt/ros/humble/setup.bash
ros2 bag play rosbags/final_project/f1tenth_run_02
ros2 bag play rosbags/final_project/f1tenth_run_02 --rate 0.5
```

### 5. Reindex If Interrupted
```bash
ros2 bag reindex rosbags/final_project/f1tenth_run_02 sqlite3
```
