# 📦 F1Tenth ROS 2 Rosbag Archive & Procedure

This directory contains compressed ROS 2 Humble rosbags (`zstd`) recorded from live 10-lap autonomous runs on the **Bahrain Sakhir GP** circuit using `gym_bridge`, `main_overtake_node`, and `lidar_race_node`.

> ☁️ **Download Full Rosbag Archive (Google Drive — All Runs & Splits):**
> **[https://drive.google.com/drive/folders/1_ETWOQtrtOtv5eGqhltqqdkV9DJ3L_pQ?usp=drive_link](https://drive.google.com/drive/folders/1_ETWOQtrtOtv5eGqhltqqdkV9DJ3L_pQ?usp=drive_link)**
> Download and extract into `rosbags/` (keeping `metadata.yaml` alongside its `*.db3.zstd` split files), then run `ros2 bag info` or `ros2 bag play` as shown below.

---

## 📁 Recorded Bags

| Bag Directory | Challenge / Track | Format & Size | Duration & Messages | Key Topics / How to Generate |
| :--- | :--- | :--- | :--- | :--- |
| `rosbags/final_project/f1tenth_run_01` *(local, gitignored)* | **Final Project Challenge 1 — Static Obstacles** (`Sakhir_map_edited_01`, 1 URDF robot, 10 laps, `0` collisions, best `64.369 s`) | SQLite3 + `zstd` (`12` splits, `253.3 MiB`) | `660.19 s`, `495,632` msgs | `/scan`, `/drive`, `/ego_racecar/odom`, `/ego_robot_description`, `/lap_count`, `/lap_time`, `/best_lap_time`, `/lap_hud_markers`, `/tf` *(re-record: `./scripts/run_challenge.sh static rosbags/final_project/f1tenth_run_01 true`)* |
| `rosbags/final_project/f1tenth_run_02` *(local, gitignored)* | **Final Project Challenge 2 — Dynamic Obstacles** (`Sakhir_map_edited_01`, 4 URDF robots @ 5 m spacing, `main_overtake_node` + 3× `lidar_race_node`, 10 laps, `0` collisions, best `65.080 s`) | SQLite3 + `zstd` (`44` splits, `1.1 GiB`) | `967.89 s`, `2,070,209` msgs | `/scan`, `/opp_scan{,2,3}`, `/drive`, `/opp_drive{,2,3}`, `/ego_racecar/odom`, `/opp_racecar{,2,3}/odom`, `/ego` & `/opp{,2,3}_robot_description`, `/lap_count`, `/lap_time`, `/best_lap_time`, `/tf` *(re-record: `./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true`)* |
| [`rosbags/sakhir_gp_10_laps/`](sakhir_gp_10_laps/) | Baseline `Sakhir_map` 10-lap run (`0` collisions) | SQLite3 + `zstd` (7 splits, `158.3 MiB`) | `410.62 s`, `290,893` msgs | `/scan`, `/drive`, `/ego_racecar/odom`, `/lap_hud_markers`, `/tf` |

> **Why are `rosbags/final_project/f1tenth_run_*` gitignored?** Multi-agent `ros2 bag record -a` archives exceed 1 GB uncompressed/split; ignoring them keeps `F1Tenth_Final_Project` fast to clone on a new PC. Record them locally with `./scripts/run_challenge.sh` (see [`HANDOVER.md`](../HANDOVER.md)).

---

## 🛠️ Complete Rosbag Procedure (Record, Inspect, Replay & Troubleshoot)

### 0. Prerequisites

Source ROS 2 Humble and the workspace before running any `ros2 bag` command:

```bash
cd ~/F1Tenth-Repository
source /opt/ros/humble/setup.bash
source install/setup.bash
```

If `zstd` compression is not installed yet:

```bash
sudo apt-get update && sudo apt-get install -y ros-humble-rosbag2-compression-zstd
```

---

### 1. Recording a New Rosbag

1. **Terminal 1 — Start the Simulator & AI Controller:**
   ```bash
   ./run_race.sh race
   ```
   *(Or launch `./scripts/run_challenge.sh` for Challenge 1 / Challenge 2.)*

2. **Terminal 2 — Verify active topics:**
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 topic list
   ```

3. **Terminal 2 — Record with `zstd` compression & GitHub-safe file splits (`<45 MB` per chunk):**
   - **Single-Agent (10-Lap Time Attack):**
     ```bash
     ros2 bag record -o rosbags/sakhir_gp_10_laps \
       --compression-mode file \
       --compression-format zstd \
       --max-bag-size 45000000 \
       /scan /drive /ego_racecar/odom /tf /tf_static /lap_hud_markers \
       /lap_count /lap_time /best_lap_time
     ```
   - **Multi-Agent / All Topics (`-a`):**
     ```bash
     ros2 bag record -a -o rosbags/my_run \
       --compression-mode file \
       --compression-format zstd \
       --max-bag-size 45000000
     ```

   > **Why `--max-bag-size 45000000`?** GitHub warns at `50 MB` and rejects files `>= 100 MB`. Splitting at `45 MB` keeps every `.db3.zstd` file well under `50 MB` while `ros2 bag info` and `ros2 bag play` still treat the folder as one seamless bag.

4. **Stop recording cleanly:**
   Press **`Ctrl+C`** (or send `SIGINT`) once the 10-lap run finishes. Wait for `[rosbag2_recorder]: Recording stopped` so `metadata.yaml` and the final `.db3.zstd` chunk are flushed and closed properly.

---

### 2. Inspecting a Rosbag

Check bag duration, total size, message counts, and topic types:

```bash
source /opt/ros/humble/setup.bash
ros2 bag info rosbags/sakhir_gp_10_laps
# Or for final project runs:
ros2 bag info rosbags/final_project/f1tenth_run_01
ros2 bag info rosbags/final_project/f1tenth_run_02
```

---

### 3. Replaying a Rosbag

#### A. Quick CLI Playback
```bash
source /opt/ros/humble/setup.bash

# Normal speed (1.0x)
ros2 bag play rosbags/sakhir_gp_10_laps

# Half speed (0.5x) for cornering inspection
ros2 bag play rosbags/sakhir_gp_10_laps --rate 0.5

# Start paused (press SPACE to play/pause) and loop continuously
ros2 bag play rosbags/sakhir_gp_10_laps --start-paused --loop
```

#### B. Visual Playback in RViz2
To watch the recorded `/scan`, `/tf`, and `/lap_hud_markers` in RViz2 without running the physics simulator:

1. **Terminal 1 — Open RViz2 with the project layout:**
   ```bash
   source /opt/ros/humble/setup.bash && source install/setup.bash
   rviz2 -d src/f1tenth_gym_ros/launch/gym_bridge.rviz
   ```
   *(On WSL2, prefix with `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` if the map renders black.)*

2. **Terminal 2 — Play the rosbag:**
   ```bash
   source /opt/ros/humble/setup.bash
   ros2 bag play rosbags/sakhir_gp_10_laps
   ```

3. **Terminal 3 (Optional) — Monitor live topics during playback:**
   ```bash
   ros2 topic echo /drive
   ros2 topic echo /lap_count
   ```

---

### 4. Maintenance & Troubleshooting

- **Missing or corrupted `metadata.yaml` (if recording was killed abruptly):**
  ```bash
  ros2 bag reindex rosbags/sakhir_gp_10_laps sqlite3
  ```
- **Re-compress an uncompressed `.db3` bag into `zstd` splits:**
  Create a `convert.yaml` with `compression_mode: file`, `compression_format: zstd`, and `max_bagfile_size: 45000000`, then run:
  ```bash
  ros2 bag convert -i rosbags/raw_bag -o convert.yaml
  ```
