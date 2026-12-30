# simple_slam

[![Release .deb](https://github.com/eieioF11/simple_slam/actions/workflows/release.yml/badge.svg)](https://github.com/eieioF11/simple_slam/actions/workflows/release.yml)

`simple_slam` is a ROS 2 package for LiDAR SLAM with loop closure, pose graph optimization, map building, and 3D visualization.

The repository provides two implementations:

- **v1**: scan-matching based SLAM using `scan_matcher` (ICP/NDT/GICP/Small GICP). It does not use LiDAR-inertial odometry or IMU data.
- **v2**: tightly coupled LiDAR-inertial odometry using `lio_odometry` and GTSAM.

Both implementations are organized as composable ROS 2 components. The launch file for v1 uses `simple_slam_v1.launch.py` or `simple_slam_2D_v1.launch.py`; v2 uses `simple_slam.launch.py`.

## Features

- 3D or 2D scan matching in v1
- Tightly coupled LiDAR-inertial odometry with GTSAM in v2
- Local and global point-cloud map generation
- Loop-constraint detection and pose graph optimization
- TF broadcasting for `odom` and `base_link`
- Browser-based 3D/2D Web Viewer (accessible from PC/tablet/mobile on the same LAN, with SLAM launch control, rosbag recording/management, saved 3D/2D map preview & deletion, YAML parameter editor, `/diagnostics` sensor monitoring, system resource gauges, and host shutdown)
- Composable nodes for intra-process communication

## Package Structure

```text
simple_slam/
├── simple_slam/             # Launch files, configuration, and the viewer component
├── scan_matcher/            # v1 scan-matching based SLAM
├── lio_odometry/            # Tightly coupled LiDAR-inertial odometry
├── loop_closure/            # Loop-constraint detection
├── map_builder/             # Point-cloud and occupancy-grid map generation
├── pose_graph_optimizer/    # Pose graph optimization
├── small_gicp/              # Small GICP library submodule
└── docker/                  # Docker Compose configuration
```

The workspace also requires the `extension_node` package from [ros2_common_tools](https://github.com/eieioF11/ros2_common_tools).

## ROS 2 and System Dependencies

The package uses the following ROS 2 dependencies:

- `rclcpp`
- `rclcpp_components`
- `ament_index_cpp`
- `std_msgs`
- `sensor_msgs`
- `nav_msgs`
- `diagnostic_msgs`
- `std_srvs`
- `tf2_ros`
- `tf2`
- `tf2_eigen`
- `tf2_geometry_msgs`
- `laser_geometry` (v1 2D only)
- `pcl_conversions`

It also depends on Boost, PCL, OpenMP, Eigen, GTSAM, and the bundled `small_gicp` submodule. No OpenGL / GLFW / Iridescence / spdlog / TBB dependencies are required.

### Ubuntu packages

Install the system packages:

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake libomp-dev libboost-all-dev \
  libpcl-dev libeigen3-dev
```

### GTSAM

The v2 implementation uses GTSAM 4.2.0:

```bash
git clone https://github.com/borglab/gtsam.git
cd gtsam
git checkout 4.3a0

cmake -S . -B build \
  -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
  -DGTSAM_BUILD_TESTS=OFF \
  -DGTSAM_WITH_TBB=OFF \
  -DGTSAM_USE_SYSTEM_EIGEN=ON \
  -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF
cmake --build build --parallel "$(nproc)"
sudo cmake --install build
sudo ldconfig
```

## Workspace Setup

Initialize the repository submodules and install `ros2_common_tools` in the same ROS 2 workspace:

```bash
cd ~/ros2_ws/src/simple_slam
git submodule update --init --recursive

cd ~/ros2_ws/src
git clone -b jazzy --recursive https://github.com/eieioF11/ros2_common_tools.git
```

From the Jazzy ROS 2 environment, install ROS dependencies:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build

Build all packages required by this repository:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

To build the repository packages explicitly, use:

```bash
colcon build --symlink-install \
  --packages-select small_gicp scan_matcher lio_odometry loop_closure \
  map_builder pose_graph_optimizer simple_slam
```

## Run

### v1: scan-matching SLAM

v1 uses `scan_matcher` and does not use `lio_odometry` or IMU data.

For 3D point-cloud input:

```bash
ros2 launch simple_slam simple_slam_v1.launch.py
```

The 3D v1 launch remaps `in_points` to `/velodyne_points`.

For 2D `LaserScan` input:

```bash
ros2 launch simple_slam simple_slam_2D_v1.launch.py
```

The 2D v1 launch remaps `in_scan` to `/scan`.

Both v1 launch files start the scan matcher, pose graph optimizer, map builder, loop closure, and viewer components.

### v2: LiDAR-inertial SLAM

v2 uses tightly coupled LiDAR-inertial odometry and requires both point-cloud and IMU input.

```bash
ros2 launch simple_slam simple_slam.launch.py
```

The v2 launch starts LiDAR-inertial odometry, pose graph optimization, map building, loop closure, and visualization:

```bash
# Filename variant (currently equivalent to the standard v2 launch)
ros2 launch simple_slam simple_slam_no_viewer.launch.py

# Simulation/rosbag variant with use_sim_time enabled
ros2 launch simple_slam simple_slam_sim.launch.py
```

The v2 launch files remap the inputs to:

```text
Point cloud: /livox/lidar
IMU:         /livox/imu
```

For v2, remap `in_points` and `imu` or update the launch file when using another sensor. v1 needs only `in_points` for 3D or `in_scan` for 2D.

### Web Viewer

Launch the Web Viewer standalone (recommended when starting/stopping SLAM from the browser):

```bash
ros2 launch simple_slam web_viewer.launch.py web_port:=8080
```

Or launch SLAM together with the Web Viewer:

```bash
ros2 launch simple_slam simple_slam_web.launch.py web_port:=8080
```

Open `http://<host-ip>:8080` from a browser on any PC, tablet, or smartphone on the same network. If a firewall is enabled, allow the port (e.g., `sudo ufw allow 8080/tcp`).

Parameters can be configured in `simple_slam/config/web_viewer_param.yaml` (such as `host`, `port`, `launch_dir`, `default_rosbag_dir`, `default_map_dir`, and `shutdown_command`).

#### Host Shutdown Permission (Polkit)

To use the **Shutdown** button in the Web Viewer without interactive password authentication (including over SSH or headless setups), add a Polkit rule for the current user (`$USER`):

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

The YAML parameter files are under:

```text
simple_slam/config/3D_v1/
simple_slam/config/2D_v1/
simple_slam/config/3D/
simple_slam/config/3D_sim/
simple_slam/config/web_viewer_param.yaml
```

v1 settings include the scan-matcher type, voxel and keyframe thresholds, and registration parameters. v2 settings add LiDAR/IMU extrinsics and IMU noise parameters.

## Runtime Topics

Inputs:

```text
# v1 3D
in_points

# v1 2D
in_scan

# v2
in_points
imu
```

Selected outputs:

```text
scan_matcher/out_points
scan_matcher/local_map
scan_matcher/keyframe_odom
optimized_path
map_builder/global_map
map
loop_closure/constraint
factor_graph_markers
```

## Docker

A minimal multi-stage Dockerfile (`ros:jazzy-ros-core`, no desktop GUI / X11 / OpenGL / TBB dependencies) is provided under `docker/`:

```bash
# Build image (adjust BUILD_JOBS for your CPU / RAM)
./docker/build.sh --build-arg BUILD_JOBS=4

# Run SLAM + Web Viewer (open http://localhost:8080)
docker run --rm -it --network host --ipc host \
  -v ~/map:/root/map \
  -v ~/rosbag:/root/rosbag \
  simple_slam:jazzy

# Or launch via Docker Compose
docker compose -f docker/docker-compose.yml up simple_slam
```

## Notes

- The C++17 build is configured with `-O3` and optional OpenMP support.
- Source the ROS 2 and workspace environments before launching:

  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/ros2_ws/install/setup.bash
  ```

- Check topic names with `ros2 topic list` and active parameters with `ros2 param list`.
