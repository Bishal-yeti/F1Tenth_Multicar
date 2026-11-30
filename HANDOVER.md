# F1Tenth Final Project — Fresh-PC Installation & Continuation Handover (`Sakhir_map_edited_01`)

> **Target GitHub Repository**: `https://github.com/Bishal-yeti/F1Tenth_Final_Project.git`  
> **ROS 2 Target**: ROS 2 Humble on Ubuntu 22.04 LTS *(native Linux or Windows 11 WSL2)*  
> **Verified State Date**: `2026-11-30`

This guide lets you clone the complete working project onto another PC, install the entire ROS 2 + `f1tenth_gym` environment cleanly from scratch, verify that everything builds and runs, and immediately finish the remaining live ROS 2 recordings and evidence videos.

---

## 1. Handover Summary & Current Status

### What Is Already Done vs. Remaining on Next PC

| Task Item | Status | Notes / Evidence |
| :--- | :---: | :--- |
| Exact user-edited map (`Sakhir_map_edited_01`) | **Done** | Preserved 100% unmodified in [`src/f1tenth_gym_ros/maps/`](src/f1tenth_gym_ros/maps/) |
| Original Sakhir spawn + 3-car `5.0 m` formation | **Done** | Anchored at original spawn `(30.78, -22.72, -2.635)` `+0.65 m` clear lane |
| Authentic URDF racecars in RViz2 (no spheres/blocks) | **Done** | `Transient Local` QoS on `RobotModel`, `OPP-RobotModel`, `OPP2-RobotModel`; sphere marker removed |
| Oriented 4-wheel F1Tenth car renderer (`scripts/render_video.py`) | **Done** | Renders oriented chassis, 4 wheels, rear wing, LiDAR puck, wrapped HUD text (zero circles) |
| Lockstep multi-agent ROS 2 bridge (`gym_bridge.py`) | **Done** | Prevents multi-agent callback starvation and aligns `0.01 s` `sim_steps` timestamps |
| Controller tuning (`MainOvertakeCore` + 2× `lidar_race_node`) | **Done** | Tuned `W4` (`car_width_safety=0.36`, `bubble_radius=0.50`, `side_guard_dist=0.48`) |
| Headless 10-lap Static & 3-car Dynamic verification | **Done** | `0` collisions across all cars; CSVs & `.pkl` logs saved in [`data/final_project/`](data/final_project/) |
| Live ROS 2 Challenge 1 (`f1tenth_run_01`) & Challenge 2 (`f1tenth_run_02`) rosbags | **Done** | Both 10-lap live ROS 2 runs passed (`0` collisions); bags verified with `info` & `play --rate 0.5` *(gitignored locally due to size; re-recordable anytime)* |
| Final 10-lap MP4 evidence videos (`static` & `dynamic`) | **Done** | Both `1280×720` H.264 MP4s rendered & visually verified in [`videos/`](videos/) |
| Live URDF `Transient Local` QoS check & final doc sync | **Done** | Verified `Durability: TRANSIENT_LOCAL` on `/ego`, `/opp`, `/opp2_robot_description`; all docs synced |

---

### Exact Vehicle & Spawn Configuration (`Sakhir_map_edited_01`)

- **Track**: `src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.{png,yaml}` (`2000×2000`, `0.05695 m/px`, origin `[-26.16613846019197, -46.60161969973893, 0.000000]`). All user-drawn obstacles, wavy lines, and dot markers are untouched.
- **Starting Grid (`stheta = -2.635 rad`, bottom-right straightaway)**:
  The original Sakhir spawn `(30.78, -22.72, -2.635)` sits on a thin hand-drawn wavy line, so the formation is shifted `+0.65 m` laterally into the adjacent clear lane with **3 cars total** spaced **`5.0 m`** apart:
  - **Main Car (`ego_racecar`, Blue, `main_overtake_node`)**: `(31.0954, -23.2884, -2.635)` *(rear of formation)*
  - **Opponent 1 (`opp_racecar`, Orange, `opp_lidar_1` / `lidar_race_node`)**: `(26.7234, -25.7144, -2.635)` *(`+5.0 m` ahead)*
  - **Opponent 2 (`opp_racecar2`, Green, `opp_lidar_2` / `lidar_race_node`)**: `(22.3514, -28.1404, -2.635)` *(`+10.0 m` ahead)*
- **Controllers**:
  - Main car runs [`MainOvertakeCore`](src/controllers/controllers/main_overtake_core.py) (`car_width_safety = 0.36 m`, `bubble_radius = 0.50 m`, `side_guard_dist = 0.48 m`, `fov_angle_deg = 140.0°`, `max_speed = 11.0 m/s`, `min_speed = 3.2 m/s`, `a_brake = 6.2 m/s²`, `a_lat_max = 7.5 m/s²`, `safety_margin = 1.75 m`).
  - Both opponent robot cars run our previous project's `lidar_race_node` (`RealLidarRaceCore` with `adaptive_pace=False`, `side_guard=True`, `max_speed=4.4 m/s`, `min_speed=2.4 m/s`, `enable_gui=False`, `enable_hud=False`, `enable_csv=False`).

---

### Verified 10-Lap Results (`2026-11-30`)

| Challenge | Environment | Laps | Collisions | Best Lap | Mean Lap | Total Time | Min Clearance | Artifacts |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **1. Static Obstacles** | Headless RK4 (`MainOvertakeCore`) | `10 / 10` | `0` | `65.270 s` *(Lap 5)* | `65.503 s` | `655.0 s` | `0.224 m` | [`challenge1_static_laps.csv`](data/final_project/challenge1_static_laps.csv), [`static.pkl`](data/final_project/static.pkl) |
| **1. Static Obstacles** | **Live ROS 2** (`main_overtake_node`) | `10 / 10` | **`0`** | **`64.710 s`** *(Lap 1)* | `65.403 s` | `654.030 s` | `0.237 m` | [`ros_challenge1_static_laps.csv`](data/final_project/ros_challenge1_static_laps.csv), `f1tenth_run_01` (`254.1 MiB`, `671.60 s`, `498,174` msgs) |
| **2. Dynamic Obstacles (3 Cars @ 5 m)** | Headless RK4 (`MainOvertakeCore` + `2× RealLidarRaceCore`) | `10 / 10` | **`0` (all 3 cars)** | `65.430 s` *(Lap 9)* | `69.456 s` | `694.6 s` | `0.233 m` | [`challenge2_dynamic_laps.csv`](data/final_project/challenge2_dynamic_laps.csv), [`dynamic.pkl`](data/final_project/dynamic.pkl), **`8` overtakes** (`4×` Opp 1, `4×` Opp 2) |
| **2. Dynamic Obstacles (3 Cars @ 5 m)** | **Live ROS 2** (`main_overtake_node` + `2× lidar_race_node`) | `10 / 10` | **`0` (all 3 cars)** | **`65.350 s`** *(Lap 3)* | `69.332 s` | `693.320 s` | `0.233 m` | [`ros_challenge2_dynamic_laps.csv`](data/final_project/ros_challenge2_dynamic_laps.csv), `f1tenth_run_02` (`812.8 MiB`, `716.83 s`, `1,638,587` msgs) |

---

## 2. Complete Fresh-PC Installation Procedure

### Prerequisites
- **OS**: **Ubuntu 22.04 LTS** *(recommended)* **or** **Windows 11 with WSL2 (`Ubuntu-22.04`)**:
  ```powershell
  # On Windows 11 PowerShell (only if WSL2 Ubuntu-22.04 is not installed yet):
  wsl --install -d Ubuntu-22.04
  ```
- **Tools**: `git`, `sudo` access, and an active internet connection.

### Clone the Repository
Inside Ubuntu 22.04 / WSL2 terminal:
```bash
cd ~
git clone https://github.com/Bishal-yeti/F1Tenth_Final_Project.git
cd F1Tenth_Final_Project
chmod +x setup_f1tenth.sh run_race.sh scripts/*.sh
```

---

### Option A — Automated 1-Command Installation (Recommended)

```bash
./setup_f1tenth.sh
```

What `./setup_f1tenth.sh` does automatically in 6 stages:
1. **Installs ROS 2 (`humble` on Ubuntu 22.04)** if `/opt/ros/$ROS_DISTRO/setup.bash` is missing.
2. **Installs all required APT dependencies**: `rviz2`, `ackermann-msgs`, `nav2-map-server`, `nav2-lifecycle-manager`, `xacro`, `robot-state-publisher`, `teleop-twist-keyboard`, `tf-transformations`, `rosbag2-compression-zstd`, `python3-colcon-common-extensions`, `python3-pip`, `python3-tk`, and `ffmpeg`.
3. **Installs pinned Python scientific stack & `f1tenth_gym`**: `gym==0.19.0`, `numpy==1.22.0`, `scipy<1.12.0`, `numba>=0.55.2`, `Pillow`, `PyYAML`, `pyglet<1.5`, `pyopengl`, `transforms3d`, `shapely`, `matplotlib`, plus editable clone of `f1tenth/f1tenth_gym` at `~/f1tenth_gym`.
4. **Configures `sim.yaml` & removes `python3-coverage` conflict**, then applies the universal single-sampler GLSL 1.20 RViz2 Map shader patch (prevents black map textures in WSL2 / Mesa OpenGL) and adds ROS 2 + `llvmpipe` exports to `~/.bashrc`.
5. **Clean builds the ROS 2 workspace** (`rm -rf build/ install/ log/ && colcon build --symlink-install`).
6. **Runs an automated Python smoke check** verifying `f110_gym`, all controllers (`main_overtake_node`, `lidar_race_node`, `qualifier_node`, `gap_node`), `telemetry_gui`, and the active map path.

When done, load the environment in your current shell:
```bash
source ~/.bashrc
source ~/F1Tenth_Final_Project/install/setup.bash
```

---

### Option B — Full Manual Step-by-Step Installation

Use these exact commands if you prefer to install each component yourself instead of running `./setup_f1tenth.sh`:

#### 1. Install ROS 2 Humble Desktop (Ubuntu 22.04)
```bash
sudo apt update && sudo apt install -y locales software-properties-common curl gnupg lsb-release build-essential git
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-humble-desktop
```

#### 2. Install ROS 2 Simulation, RViz2, Rosbag Compression & Media Packages
```bash
sudo apt install -y \
  ros-humble-rviz2 \
  ros-humble-ackermann-msgs \
  ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-teleop-twist-keyboard \
  ros-humble-tf-transformations \
  ros-humble-rosbag2-compression-zstd \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pip \
  python3-tk \
  ffmpeg

# Remove python3-coverage if present (conflicts with colcon/ament_python test hooks)
sudo apt purge -y python3-coverage || true
python3 -m pip uninstall -y coverage || true
```

#### 3. Install Pinned Python Dependencies & `f1tenth_gym`
```bash
python3 -m pip install --upgrade "pip<24.1" "setuptools==58.2.0" "wheel<0.40.0"
python3 -m pip install \
  "gym==0.19.0" \
  "numpy==1.22.0" \
  "scipy>=1.7.3,<1.12.0" \
  "numba>=0.55.2" \
  "Pillow>=9.0.1" \
  "PyYAML>=5.3.1" \
  "pyglet<1.5" \
  "pyopengl" \
  "transforms3d>=0.4.1" \
  "shapely>=1.8.5" \
  "matplotlib>=3.5.0"

git clone https://github.com/f1tenth/f1tenth_gym.git ~/f1tenth_gym
cd ~/f1tenth_gym
python3 -m pip install -e . --no-build-isolation --no-deps
```

#### 4. *(WSL2 / Mesa Users Only)* Prevent Black RViz2 Map Texture
If running inside WSL2 (`/mnt/wslg`), force software `llvmpipe` rendering (note `run_race.sh` and `challenge_launch.py` also set this automatically at launch):
```bash
cat << 'EOF' >> ~/.bashrc
source /opt/ros/humble/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
EOF
source ~/.bashrc
```
*(If RViz2's map pane ever renders solid black on your GPU, run `./setup_f1tenth.sh` once or apply the GLSL 1.20 single-sampler shader block shown around lines 138–166 of `setup_f1tenth.sh`.)*

#### 5. Build the Workspace & Verify Imports
```bash
cd ~/F1Tenth_Final_Project
source /opt/ros/humble/setup.bash
sudo rosdep init || true
rosdep update
rm -rf build/ install/ log/
colcon build --symlink-install
source install/setup.bash

python3 -c "import f110_gym, gym, numpy, scipy, numba; from controllers.main_overtake_core import MainOvertakeCore; from controllers.lidar_race_core import RealLidarRaceCore; print('OK')"
```

---

## 3. Step-by-Step Continuation Workflow on the New PC

All physics, spawns, URDF RViz2 settings, and `W4` overtaking gains are already in place and headless-verified. Continue in this exact order on the new PC:

### Step 1 — Quick Visual Check in RViz2
```bash
cd ~/F1Tenth_Final_Project
source /opt/ros/humble/setup.bash && source install/setup.bash

# Inspect Challenge 2 (3 URDF racecars @ 5m spacing from original spawn, ego at rear)
./run_race.sh dynamic
```
Confirm in RViz2:
- All **3 URDF racecars** appear properly (Blue `ego_racecar` rear, Orange `opp_racecar` +5 m, Green `opp_racecar2` +10 m — no circles or blocks).
- The `Sakhir_map_edited_01` map and Lap Counter / Timer GUI render cleanly.
- Press `Ctrl+C` once satisfied. (Optionally repeat with `./run_race.sh static`.)

### Step 2 — Record & Verify Fresh 10-Lap Live ROS 2 Rosbags
Run Challenge 1 (`f1tenth_run_01`) and Challenge 2 (`f1tenth_run_02`). Each command launches ROS 2 + controllers, records all topics with `zstd` compression, stops cleanly after Lap 10, and prints `ros2 bag info`:

```bash
cd ~/F1Tenth_Final_Project
source /opt/ros/humble/setup.bash && source install/setup.bash

# Challenge 1 — Static Obstacles (pass 'true' for RViz GUI, or 'false' for headless faster execution)
./scripts/run_challenge.sh static rosbags/final_project/f1tenth_run_01 true

# Challenge 2 — Dynamic 3-Car Overtaking @ 5m spacing
./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
```

Verify the saved CSVs and test rosbag inspection + half-speed replay:
```bash
cat data/final_project/ros_challenge1_static_laps.csv
cat data/final_project/ros_challenge2_dynamic_laps.csv

ros2 bag info rosbags/final_project/f1tenth_run_01
ros2 bag info rosbags/final_project/f1tenth_run_02

# Test replay (press Ctrl+C after a few seconds):
ros2 bag play rosbags/final_project/f1tenth_run_01 --rate 0.5
ros2 bag play rosbags/final_project/f1tenth_run_02 --rate 0.5
```

### Step 3 — Render Both 10-Lap MP4 Evidence Videos (Fast, Uses Already-Verified `.pkl` Logs)
You do **not** need to re-run the headless simulator unless you change controller parameters; `data/final_project/static.pkl` and `data/final_project/dynamic.pkl` are already included in the repository:

```bash
cd ~/F1Tenth_Final_Project
python3 scripts/render_video.py data/final_project/static.pkl  videos/final_project_challenge1_static.mp4
python3 scripts/render_video.py data/final_project/dynamic.pkl videos/final_project_challenge2_dynamic.mp4

# Optional stream & frame check:
ffprobe -v error -select_streams v:0 -show_entries stream=codec_name,width,height -show_entries format=duration -of compact videos/final_project_challenge1_static.mp4
ffprobe -v error -select_streams v:0 -show_entries stream=codec_name,width,height -show_entries format=duration -of compact videos/final_project_challenge2_dynamic.mp4
```

### Step 4 — Final Documentation Sync & Submission Push
After completing Steps 2–3 on the new PC:
1. Update the Live ROS 2 tables & `ros2 bag info` rows in [`docs/FINAL_PROJECT.md`](docs/FINAL_PROJECT.md) and [`README.md`](README.md) with the exact recorded numbers from `ros_challenge1_static_laps.csv` and `ros_challenge2_dynamic_laps.csv`.
2. Commit and push your final submission (note `rosbags/final_project/f1tenth_run_*` is gitignored due to size; share or back up the bag archive externally or via Google Drive if required):
   ```bash
   git add -A
   git commit -m "Add final live ROS 2 10-lap results and rendered challenge videos"
   git push
   ```

---

## 4. Repository Structure & Key Engineering Fixes Already Completed

| Path | Purpose |
| :--- | :--- |
| [`src/controllers/controllers/main_overtake_core.py`](src/controllers/controllers/main_overtake_core.py) | Main-car reactive Follow-the-Gap + Disparity Extender + Side-Guard core (`W4`: `cw=0.36`, `b=0.50`, `sg=0.48`) |
| [`src/controllers/controllers/main_overtake_node.py`](src/controllers/controllers/main_overtake_node.py) | Main-car ROS 2 node: lap counter, lap timer, CSV logging, live Tkinter GUI, RViz2 HUD (sphere target removed) |
| [`src/controllers/controllers/lidar_race_core.py`](src/controllers/controllers/lidar_race_core.py) | Previous project's `RealLidarRaceCore` (`adaptive_pace=False`, `side_guard=True`, `4.4/2.4 m/s`) used by the 2 opponent cars |
| [`src/controllers/controllers/lidar_race_node.py`](src/controllers/controllers/lidar_race_node.py) | Parameterized ROS 2 opponent node (`/opp_scan{,2}`, `/opp_racecar{,2}/odom`, `/opp_drive{,2}`) |
| [`src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py`](src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge.py) | Multi-agent bridge with `qos=1` command queues, lockstep command waiting, and `0.01 s`-aligned `sim_steps` timestamps |
| [`src/f1tenth_gym_ros/launch/challenge_launch.py`](src/f1tenth_gym_ros/launch/challenge_launch.py) | Launches `mode:=static` or `mode:=dynamic` (3 URDF cars @ `5 m`), optional `ros2 bag record` |
| [`src/f1tenth_gym_ros/launch/gym_bridge.rviz`](src/f1tenth_gym_ros/launch/gym_bridge.rviz) | RViz2 config with `Transient Local` durability on `/ego_robot_description`, `/opp_robot_description`, `/opp2_robot_description` |
| [`src/f1tenth_gym_ros/config/sim.yaml`](src/f1tenth_gym_ros/config/sim.yaml) | Simulator config set to `Sakhir_map_edited_01`, `num_agent: 3`, and the 3-car original-spawn formation |
| [`src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png`](src/f1tenth_gym_ros/maps/Sakhir_map_edited_01.png) | Exact unmodified user-edited Sakhir map |
| [`scripts/competition_sim.py`](scripts/competition_sim.py) | Headless RK4 verifier with unwrapped centerline overtake counter & all-agent collision detection |
| [`scripts/render_video.py`](scripts/render_video.py) | Renders `1280×720` H.264 videos with oriented 4-wheel F1Tenth racecars and wrapped unclipped HUD |
| [`scripts/run_challenge.sh`](scripts/run_challenge.sh) | Automated ROS 2 challenge launcher + `zstd` bag recorder + clean 10-lap shutdown |
| [`setup_f1tenth.sh`](setup_f1tenth.sh) | One-command fresh-PC installer, configurator & smoke tester |
| [`run_race.sh`](run_race.sh) | Interactive launcher (`static`, `dynamic`, `overtake`, `race`, `sim`, `lidar`, `bench`, `map`, `guide`) |

---

## 5. Troubleshooting Quick Reference

- **URDF cars don't show in RViz2**: Verify `gym_bridge.rviz` keeps `Durability Policy: Transient Local` on `RobotModel`, `OPP-RobotModel`, and `OPP2-RobotModel` (`robot_state_publisher` publishes robot descriptions once with transient-local durability).
- **RViz2 map area is solid black (WSL2 / Intel / AMD)**: Ensure `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` is exported or launch via `./run_race.sh static` / `./run_race.sh dynamic` (which calls `ensure_rviz_map_ready`).
- **`ros2 bag info` / `play` fails on `.db3.zstd`**: Install `sudo apt install -y ros-humble-rosbag2-compression-zstd`.
- **Map not found after cloning to a new username/directory**: Either run `./setup_f1tenth.sh` (rewrites `sim.yaml` `map_path`) or launch via `challenge_launch.py` / `gym_bridge_launch.py` (resolves `map_path` relative to `f1tenth_gym_ros/maps`).
- **`colcon build` fails with `coverage` / `pytest` error**: Run `sudo apt purge -y python3-coverage && python3 -m pip uninstall -y coverage`.
