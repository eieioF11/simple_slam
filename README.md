# simple_slam (Lite 2D Edition)

`simple_slam` Lite 2D is an ultra-lightweight **2D LiDAR + IMU SLAM** system for ROS 2 designed to run comfortably on a **Raspberry Pi 4 (4 GB RAM)** with **Web Viewer only** (Iridescence, PCL, GTSAM, and `small_gicp` have been completely removed).

All core SLAM algorithms are implemented purely in **C++17 + Eigen3** on SE(2):

- **Frontend (`scan_matcher`)**: `sensor_msgs/LaserScan` (`/scan`) + `sensor_msgs/Imu` (`/imu`)
  - Automatic stationary gyro-Z bias calibration, IMU yaw prediction, and per-ray scan deskewing (with automatic fallback to scan-only constant-velocity prediction when IMU is unavailable)
  - Fast 2D Point-to-Line ICP (PL-ICP) with Huber robust loss, cached 2D spatial hash grid local map, and 2D correlative fallback
- **Loop Closure (`loop_closure`)**: 2D radius search + 2D correlative coarse search + fine 2D PL-ICP verification
- **Backend (`pose_graph_optimizer`)**: Pure Eigen3 sparse Cholesky (`SimplicialLDLT`) 2D SE(2) Gauss-Newton / Levenberg-Marquardt optimizer with Huber robust kernel on loop constraints
- **Map Builder (`map_builder`)**: Incremental Bayesian log-odds 2D `OccupancyGrid` (`/map`) + 2D global point cloud + pure C++ `save_map` (`map.pgm`, `map.yaml`, `map.pcd`)
- **Web Viewer (`simple_slam`)**: Zero-external-JS browser viewer defaulting to **2D Map** view (with live scan, trajectory, robot pose, SLAM launcher, Rosbag recorder/manager, YAML parameter editor, JSK-style CPU/Mem/Temp/Disk gauges, and host shutdown)

## Package Structure

```text
simple_slam/
├── simple_slam/             # Pure-Eigen3 2D core headers, Web Viewer, 2D launch & config
├── scan_matcher/            # 2D LiDAR + IMU scan matcher frontend
├── loop_closure/            # 2D loop closure detector
├── pose_graph_optimizer/    # Pure Eigen3 2D SE(2) pose graph optimizer
├── map_builder/             # Incremental 2D OccupancyGrid & map saver
└── docker/                  # Docker Compose configuration
```

The workspace also requires `common_utils` and `extension_node` from [ros2_common_tools](https://github.com/eieioF11/ros2_common_tools).

## Minimal Dependencies (Raspberry Pi 4 Friendly)

No PCL, GTSAM, Iridescence, OpenGL, GLFW, TBB, or `small_gicp` required!

### Ubuntu / Raspberry Pi OS (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake libeigen3-dev libboost-dev libboost-system-dev
```

## Workspace Setup

```bash
cd ~/ros2_ws/src
git clone -b jazzy --recursive https://github.com/eieioF11/ros2_common_tools.git

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build

On Raspberry Pi 4 (4 GB RAM), limiting parallel workers to 2 keeps peak build memory low:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 2 \
  --packages-select simple_slam scan_matcher loop_closure pose_graph_optimizer map_builder \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Run

### 1. All-in-one (2D SLAM + Web Viewer)

```bash
ros2 launch simple_slam simple_slam_2d_web.launch.py \
  scan_topic:=/scan imu_topic:=/imu web_port:=8080
```

### 2. Standalone Web Viewer (launch/stop SLAM from browser)

```bash
ros2 launch simple_slam web_viewer.launch.py web_port:=8080
```

Then open `http://<raspberry-pi-ip>:8080` from any PC, tablet, or smartphone on the same network, and start `simple_slam_2d.launch.py` from the top **SLAM** button.

### 3. Headless 2D SLAM only (no Web Viewer)

```bash
ros2 launch simple_slam simple_slam_2d.launch.py \
  scan_topic:=/scan imu_topic:=/imu
```

If a firewall is enabled, allow port `8080/tcp` (e.g., `sudo ufw allow 8080/tcp`).

### Host Shutdown Permission (Polkit)

To use the **Shutdown** button in the Web Viewer without interactive password authentication (including over SSH or headless Raspberry Pi setups), add a Polkit rule for the current user (`$USER`):

```bash
sudo tee /etc/polkit-1/rules.d/50-allow-simple-slam-poweroff.rules <<EOF
polkit.addRule(function(action, subject) {
  if ((action.id == "org.freedesktop.login1.power-off" ||
       action.id == "org.freedesktop.login1.power-off-multiple-sessions") &&
      subject.user == "${USER}") {
    return polkit.Result.YES;
  }
});
EOF
```

`polkit` reloads rules automatically—no reboot or rebuild is required.  
(To allow any user in the `sudo` group instead of a single user, replace `subject.user == "${USER}"` with `subject.isInGroup("sudo")`.)

## Configuration

YAML parameter files (also editable live from the Web Viewer under **Manage → Parameters (YAML)**):

```text
simple_slam/config/2D/scan_matcher_param.yaml
simple_slam/config/2D/loop_closure_param.yaml
simple_slam/config/2D/pose_graph_optimizer_param.yaml
simple_slam/config/2D/map_builder_param.yaml
simple_slam/config/web_viewer_param.yaml
```

## Runtime Topics & TF

- **Inputs**:
  - `in_scan` (`sensor_msgs/LaserScan`, default remapped to `/scan`)
  - `imu` (`sensor_msgs/Imu`, default remapped to `/imu`, optional fallback if absent)
- **TF Tree**:
  - `map -> odom` (`pose_graph_optimizer`)
  - `odom -> base_link` (`scan_matcher`)
- **Outputs**:
  - `map` (`nav_msgs/OccupancyGrid`)
  - `map_builder/global_map` (`sensor_msgs/PointCloud2`)
  - `scan_matcher/local_map` (`sensor_msgs/PointCloud2`)
  - `scan_matcher/out_points` (`sensor_msgs/PointCloud2`)
  - `scan_matcher/keyframe_odom` (`nav_msgs/Odometry`)
  - `loop_closure/constraint` (`nav_msgs/Odometry`)
  - `optimized_path` (`nav_msgs/Path`)
- **Services**:
  - `save_map` (`std_srvs/Trigger`): saves `map.pgm`, `map.yaml`, and `map.pcd` under `~/map/<timestamp>/`
