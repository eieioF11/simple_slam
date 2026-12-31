import os
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, SetParameter
from launch_ros.descriptions import ComposableNode


# LiDAR frame -> IMU frame extrinsics [x, y, z, qx, qy, qz, qw] matching mpc_navigation/launch/sim_3d.launch.py
ROBOT_T_LIDAR_IMU = {
    'ugv':       [-0.08, 0.0, -0.19, 0.0, 0.0, 0.0, 1.0],
    'quadruped': [-0.06, 0.0, -0.13, 0.0, 0.0, 0.0, 1.0],
    'drone':     [0.0,   0.0, -0.075, 0.0, 0.0, 0.0, 1.0],
    'ackermann': [0.0,   0.0, -0.20, 0.0, 0.0, 0.0, 1.0],
}


def launch_setup(context, *args, **kwargs):
    slam_share = get_package_share_directory('simple_slam')
    config_dir = LaunchConfiguration('config_dir').perform(context).strip()
    if not config_dir:
        try:
            nav_share = get_package_share_directory('mpc_navigation')
            cand = os.path.join(nav_share, 'config', 'slam3D')
            config_dir = cand if os.path.isdir(cand) else os.path.join(slam_share, 'config', '3D_sim')
        except PackageNotFoundError:
            config_dir = os.path.join(slam_share, 'config', '3D_sim')

    robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
    if robot_type not in ROBOT_T_LIDAR_IMU:
        robot_type = 'ugv'
    t_lidar_imu = ROBOT_T_LIDAR_IMU[robot_type]

    raw_lidar_topic = LaunchConfiguration('raw_lidar_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)

    ros_distro = os.environ.get('ROS_DISTRO', '')
    events_cbg_bin = f'/opt/ros/{ros_distro}/lib/rclcpp_components/component_container_events_cbg'
    container_exec = 'component_container_events_cbg' if os.path.exists(events_cbg_bin) else 'component_container_mt'

    container = ComposableNodeContainer(
        name='simple_slam_container',
        namespace='',
        package='rclcpp_components',
        executable=container_exec,
        parameters=[{'use_sim_time': True}],
        composable_node_descriptions=[
            ComposableNode(
                package='lio_odometry',
                plugin='simple_slam::LioOdometry',
                name='lio_odometry',
                parameters=[
                    os.path.join(config_dir, 'lio_odometry_param.yaml'),
                    {
                        'use_sim_time': True,
                        'lio.T_lidar_imu': t_lidar_imu,
                    },
                ],
                remappings=[
                    ('in_points', raw_lidar_topic),
                    ('imu', imu_topic),
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='pose_graph_optimizer',
                plugin='simple_slam::PoseGraphOptimizer',
                name='pose_graph_optimizer',
                parameters=[
                    os.path.join(config_dir, 'pose_graph_optimizer_param.yaml'),
                    {
                        'use_sim_time': True,
                        'pose_graph_optimizer.T_lidar_imu': t_lidar_imu,
                    },
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='map_builder',
                plugin='simple_slam::MapBuilder',
                name='map_builder',
                parameters=[
                    os.path.join(config_dir, 'map_builder_param.yaml'),
                    {'use_sim_time': True},
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='loop_closure',
                plugin='simple_slam::LoopClosure',
                name='loop_closure',
                parameters=[
                    os.path.join(config_dir, 'loop_closure_param.yaml'),
                    {'use_sim_time': True},
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )

    return [
        SetEnvironmentVariable('OMP_WAIT_POLICY', 'PASSIVE'),
        SetEnvironmentVariable('GOMP_SPINCOUNT', '0'),
        SetParameter(name='use_sim_time', value=True),
        container,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_type',
            default_value='ugv',
            description='Simulated robot preset for T_lidar_imu: ugv, ackermann, quadruped, or drone.',
        ),
        DeclareLaunchArgument('raw_lidar_topic', default_value='/sim/lidar/points'),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        DeclareLaunchArgument(
            'config_dir',
            default_value='',
            description='Optional SLAM YAML directory (defaults to mpc_navigation/config/slam3D or simple_slam/config/3D_sim).',
        ),
        OpaqueFunction(function=launch_setup),
    ])
