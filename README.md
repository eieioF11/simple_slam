# simple_slam

`simple_slam` is a ROS 2 package that performs tightly coupled LiDAR-inertial odometry, loop closure, pose graph optimization, map building, and 3D visualization.

The implementation is organized as a set of composable ROS 2 components. `simple_slam.launch.py` starts the complete component pipeline with Livox point-cloud and IMU topic remappings.

## Features

- LiDAR-inertial odometry with GTSAM
- Local and global point-cloud map generation
- Loop-constraint detection and pose graph optimization
- TF broadcasting for `odom` and `base_link`
- Iridescence-based 3D visualization
- Composable nodes for intra-process communication

## Package Structure

```text
simple_slam/
├── simple_slam/             # Launch files, configuration, and the viewer component
├── lio_odometry/            # Tightly coupled LiDAR-inertial odometry
├── loop_closure/            # Loop-constraint detection
├── map_builder/             # Point-cloud and occupancy-grid map generation
├── pose_graph_optimizer/    # Pose graph optimization
├── small_gicp/              # Small GICP library submodule
└── docker/                  # Docker Compose configuration
```

The workspace also requires the `common_utils` and `extension_node` packages from [ros2_common_tools](https://github.com/eieioF11/ros2_common_tools).

## ROS 2 and System Dependencies

The package uses the following ROS 2 dependencies:

- `rclcpp`
- `rclcpp_components`
- `std_msgs`
- `sensor_msgs`
- `nav_msgs`
- `std_srvs`
- `tf2_ros`
- `tf2`
- `tf2_geometry_msgs`
- `laser_geometry`
- `pcl_conversions`

It also depends on PCL, TBB, OpenMP, GTSAM, Eigen, Iridescence, spdlog, and the bundled `small_gicp` submodule.

### Ubuntu packages

Add the third-party package repository:

```bash
curl -s https://koide3.github.io/ppa/setup_ppa.sh | sudo bash
```

Install the system packages:

```bash
sudo apt update
sudo apt install -y \
  build-essential cmake libomp-dev libspdlog-dev libfmt-dev \
  libglm-dev libglfw3-dev libpng-dev libjpeg-dev libboost-all-dev \
  libpcl-dev libtbb-dev libeigen3-dev libiridescence-dev
```

### GTSAM

This project uses GTSAM 4.2.0:

```bash
git clone https://github.com/borglab/gtsam.git
cd gtsam
git checkout 4.2.0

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
  --packages-select small_gicp lio_odometry loop_closure \
  map_builder pose_graph_optimizer simple_slam
```

## Run

The launch files start the LiDAR-inertial odometry, pose graph optimizer, map builder, loop closure, and viewer components in a composable container.

For a live 3D setup:

```bash
ros2 launch simple_slam simple_slam.launch.py
```

The provided launch variants use the same component pipeline. Currently, `simple_slam.launch.py` and `simple_slam_no_viewer.launch.py` are equivalent and both start the viewer component. `simple_slam_sim.launch.py` enables `use_sim_time` and includes commented alternative sensor topic remappings:

```bash
# Filename variant (currently equivalent to the standard launch)
ros2 launch simple_slam simple_slam_no_viewer.launch.py

# Simulation/rosbag variant
ros2 launch simple_slam simple_slam_sim.launch.py
```

The default launch files remap the inputs to:

```text
Point cloud: /livox/lidar
IMU:         /livox/imu
```

When using another sensor, remap `in_points` and `imu`, or update the launch file.

## Configuration

The YAML parameter files are under:

```text
simple_slam/config/3D/
simple_slam/config/3D_sim/
```

Key settings include LiDAR/IMU extrinsics, frame names, voxel sizes, keyframe thresholds, and IMU noise parameters.

## Runtime Topics

Inputs:

```text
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

A Docker Compose configuration is provided in `docker/docker-compose.yml`. It is intended as a development environment and may require host-specific workspace and display settings. The container setup is not a packaged ROS 2 deployment.

## Notes

- The C++17 build is configured with `-O3` and optional OpenMP support.
- Source the ROS 2 and workspace environments before launching:

  ```bash
  source /opt/ros/jazzy/setup.bash
  source ~/ros2_ws/install/setup.bash
  ```

- Check topic names with `ros2 topic list` and active parameters with `ros2 param list`.
