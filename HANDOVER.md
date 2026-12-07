# F1Tenth_Multicar — Fresh-PC Installation & Execution Handover (`Sakhir_map_edited_01`)

> **GitHub Repository**: `https://github.com/Bishal-yeti/F1Tenth_Multicar.git`  
> **ROS 2 Target**: ROS 2 Humble on Ubuntu 22.04 LTS *(native Linux or Windows 11 WSL2)*

---

## 1. Status & Verified Numbers

| Item | Result | Evidence |
| :--- | :--- | :--- |
| Unmodified edited map (`Sakhir_map_edited_01`) | Preserved 100% | [`src/f1tenth_gym_ros/maps/`](src/f1tenth_gym_ros/maps/) |
| 4-car starting formation (`+5 m` spacing) | Ego rear + 3 Opp ahead | [`challenge_launch.py`](src/f1tenth_gym_ros/launch/challenge_launch.py) |
| Signed start/finish plane crossing | Full `437 m` on every lap | [`main_overtake_node.py`](src/controllers/controllers/main_overtake_node.py), [`lidar_race_node.py`](src/controllers/controllers/lidar_race_node.py) |
| Challenge 1 Static (`main_overtake_node`, Live ROS 2) | `10/10`, `0` col, Lap 1 `65.370 s`, best `65.000 s`, mean `65.200 s` | [`ros_challenge1_static_laps.csv`](data/final_project/ros_challenge1_static_laps.csv), [`f1tenth_run_01`](rosbags/final_project/f1tenth_run_01/) (`253.5 MiB`, `496,440` msgs) |
| Solo Comparison (`lidar_race_node`, Live ROS 2) | `10/10`, `0` col, Lap 1 `56.960 s`, best `56.320 s`, mean `56.443 s` | [`ros_solo_lidar_race_laps.csv`](data/final_project/ros_solo_lidar_race_laps.csv), [`f1tenth_run_static_lidar`](rosbags/final_project/f1tenth_run_static_lidar/) (`220.3 MiB`, `435,623` msgs) |
| Challenge 2 Dynamic (4 Cars, Live ROS 2) | `10/10`, `0` col, Lap 1 `86.075 s`, best `65.110 s`, mean `69.139 s` | [`ros_challenge2_dynamic_laps.csv`](data/final_project/ros_challenge2_dynamic_laps.csv), [`f1tenth_run_02`](rosbags/final_project/f1tenth_run_02/) (`313.1 MiB`, `1,747,564` msgs) |
| Evidence MP4 videos | `1280×720` / `640×360` H.264, `0` col | [`videos/final_project_challenge1_static.mp4`](videos/final_project_challenge1_static.mp4), [`videos/final_project_challenge2_dynamic.mp4`](videos/final_project_challenge2_dynamic.mp4), [`videos/solo_lap.mp4`](videos/solo_lap.mp4) ([solo lap YouTube](https://youtu.be/gJMBfR8s5f4)) |

---

## 2. Fresh-PC Installation (Automated or Manual)

### Clone
```bash
cd ~ && git clone https://github.com/Bishal-yeti/F1Tenth_Multicar.git && cd F1Tenth_Multicar && chmod +x setup_f1tenth.sh run_race.sh scripts/*.sh
```

### Option A — Automated 1-Command Setup
```bash
./setup_f1tenth.sh
```
When complete, source your environment:
```bash
source ~/.bashrc && source ~/F1Tenth_Multicar/install/setup.bash
```

### Option B — Manual Installation (Step by Step)

#### 1. Install ROS 2 Humble Desktop (Ubuntu 22.04)
```bash
sudo apt update && sudo apt install -y locales software-properties-common curl gnupg lsb-release build-essential git
sudo locale-gen en_US en_US.UTF-8 && sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
sudo add-apt-repository universe -y && sudo apt update
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update && sudo apt install -y ros-humble-desktop
```

#### 2. Install ROS 2 Simulation, RViz2 & Rosbag Packages
```bash
sudo apt install -y \
  ros-humble-rviz2 ros-humble-ackermann-msgs ros-humble-nav2-map-server \
  ros-humble-nav2-lifecycle-manager ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-tf-transformations ros-humble-rosbag2-compression-zstd \
  python3-colcon-common-extensions python3-rosdep python3-pip python3-tk ffmpeg
```

#### 3. Install Python Dependencies & `f1tenth_gym`
```bash
python3 -m pip install --upgrade "pip<24.1" "setuptools==58.2.0" "wheel<0.40.0"
python3 -m pip install \
  "gym==0.19.0" "numpy==1.22.0" "scipy>=1.7.3,<1.12.0" "numba>=0.55.2" \
  "Pillow>=9.0.1" "PyYAML>=5.3.1" "pyglet<1.5" "pyopengl" \
  "transforms3d>=0.4.1" "shapely>=1.8.5" "matplotlib>=3.5.0,<3.9.0"
git clone https://github.com/f1tenth/f1tenth_gym.git ~/f1tenth_gym
(cd ~/f1tenth_gym && python3 -m pip install -e . --no-build-isolation --no-deps)
```

#### 4. *(WSL2 Only)* Prevent Black RViz2 Map Texture
```bash
cat << 'EOF' >> ~/.bashrc
source /opt/ros/humble/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export GALLIUM_DRIVER=llvmpipe
EOF
source ~/.bashrc
```

#### 5. Build Workspace
```bash
cd ~/F1Tenth_Multicar && source /opt/ros/humble/setup.bash
sudo apt purge -y python3-coverage || true && python3 -m pip uninstall -y coverage || true
rm -rf build/ install/ log/ && colcon build --symlink-install && source install/setup.bash
```

---

## 3. Running Each Mode (Self-Contained Commands)

- **Challenge 1 (Solo Static — `main_overtake_node`)**:
  ```bash
  cd ~/F1Tenth_Multicar
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static
  ```
- **Solo Comparison (`lidar_race_node` on Edited Map)**:
  ```bash
  cd ~/F1Tenth_Multicar
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=static_lidar
  ```
- **Challenge 2 (4-Car Dynamic Overtaking)**:
  ```bash
  cd ~/F1Tenth_Multicar
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ros2 launch f1tenth_gym_ros challenge_launch.py mode:=dynamic
  ```
- **Record Challenge 1 Rosbag**:
  ```bash
  cd ~/F1Tenth_Multicar
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ./scripts/run_challenge.sh static rosbags/final_project/f1tenth_run_01 true
  ```
- **Record Challenge 2 Rosbag**:
  ```bash
  cd ~/F1Tenth_Multicar
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  ./scripts/run_challenge.sh dynamic rosbags/final_project/f1tenth_run_02 true
  ```
- **Inspect Challenge 1 Rosbag**:
  ```bash
  cd ~/F1Tenth_Multicar
  source /opt/ros/humble/setup.bash
  ros2 bag info rosbags/final_project/f1tenth_run_01
  ```
- **Inspect Challenge 2 Rosbag**:
  ```bash
  cd ~/F1Tenth_Multicar
  source /opt/ros/humble/setup.bash
  ros2 bag info rosbags/final_project/f1tenth_run_02
  ```

---

## 4. Troubleshooting Quick Reference

- **Separate Telemetry & Lap Monitor window (`race_monitor_node`) not appearing on another PC**: Pull the latest `main` branch (`git pull`) and rebuild (`source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash`). `race_monitor_node` now automatically falls back from Tkinter to ROS 2's built-in `PyQt5` and supports both X11 (`DISPLAY`) and Wayland (`WAYLAND_DISPLAY`); or install Tk directly with `sudo apt install -y python3-tk`.
- **URDF cars don't show in RViz2**: `gym_bridge.rviz` uses `Durability Policy: Transient Local` on all 4 `RobotModel` displays so Blue, Orange, Green, and Purple `0.58 m × 0.31 m` cars render reliably.
- **RViz2 map area is black on WSL2**: Ensure `LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe` is exported or launch via `./run_race.sh` / `challenge_launch.py`.
- **`ros2 bag info/play` fails on `.db3.zstd`**: Run `sudo apt install -y ros-humble-rosbag2-compression-zstd`.
- **`colcon build` fails with `coverage` / `pytest` error**: Run `sudo apt purge -y python3-coverage && python3 -m pip uninstall -y coverage`.
