import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, SetParameter
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share_dir = get_package_share_directory('simple_slam')
    config_dir = os.path.join(pkg_share_dir, 'config', '3D')

    lio_odometry_param = os.path.join(config_dir, 'lio_odometry_param.yaml')
    pose_graph_optimizer_param = os.path.join(config_dir, 'pose_graph_optimizer_param.yaml')
    map_builder_param = os.path.join(config_dir, 'map_builder_param.yaml')
    loop_closure_param = os.path.join(config_dir, 'loop_closure_param.yaml')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='false')
    points_topic_arg = DeclareLaunchArgument('points_topic', default_value='/velodyne_points')
    imu_topic_arg = DeclareLaunchArgument('imu_topic', default_value='/witmotion/imu')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    container = ComposableNodeContainer(
        name='simple_slam_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        parameters=[{'use_sim_time': use_sim_time}],
        composable_node_descriptions=[
            ComposableNode(
                package='lio_odometry',
                plugin='simple_slam::LioOdometry',
                name='lio_odometry',
                parameters=[lio_odometry_param, {'use_sim_time': use_sim_time}],
                remappings=[
                    ('in_points', LaunchConfiguration('points_topic')),
                    ('imu', LaunchConfiguration('imu_topic')),
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='pose_graph_optimizer',
                plugin='simple_slam::PoseGraphOptimizer',
                name='pose_graph_optimizer',
                parameters=[pose_graph_optimizer_param, {'use_sim_time': use_sim_time}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='map_builder',
                plugin='simple_slam::MapBuilder',
                name='map_builder',
                parameters=[map_builder_param, {'use_sim_time': use_sim_time}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='loop_closure',
                plugin='simple_slam::LoopClosure',
                name='loop_closure',
                parameters=[loop_closure_param, {'use_sim_time': use_sim_time}],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        points_topic_arg,
        imu_topic_arg,
        SetParameter(name='use_sim_time', value=use_sim_time),
        container,
    ])
