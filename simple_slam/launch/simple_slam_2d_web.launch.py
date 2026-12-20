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
    config_dir = os.path.join(pkg_share_dir, 'config', '2D')

    scan_matcher_param = os.path.join(config_dir, 'scan_matcher_param.yaml')
    pose_graph_optimizer_param = os.path.join(config_dir, 'pose_graph_optimizer_param.yaml')
    map_builder_param = os.path.join(config_dir, 'map_builder_param.yaml')
    loop_closure_param = os.path.join(config_dir, 'loop_closure_param.yaml')
    web_viewer_param = os.path.join(pkg_share_dir, 'config', 'web_viewer_param.yaml')

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='false')
    scan_topic_arg = DeclareLaunchArgument('scan_topic', default_value='/scan')
    imu_topic_arg = DeclareLaunchArgument('imu_topic', default_value='/imu')
    web_port_arg = DeclareLaunchArgument('web_port', default_value='8080')
    web_host_arg = DeclareLaunchArgument('web_host', default_value='0.0.0.0')

    container = ComposableNodeContainer(
        name='simple_slam_2d_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='scan_matcher',
                plugin='simple_slam::ScanMatcher',
                name='scan_matcher',
                parameters=[scan_matcher_param],
                remappings=[
                    ('in_scan', LaunchConfiguration('scan_topic')),
                    ('imu', LaunchConfiguration('imu_topic')),
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='pose_graph_optimizer',
                plugin='simple_slam::PoseGraphOptimizer',
                name='pose_graph_optimizer',
                parameters=[pose_graph_optimizer_param],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='map_builder',
                plugin='simple_slam::MapBuilder',
                name='map_builder',
                parameters=[map_builder_param],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='loop_closure',
                plugin='simple_slam::LoopClosure',
                name='loop_closure',
                parameters=[loop_closure_param],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='simple_slam',
                plugin='simple_slam::WebViewer',
                name='web_viewer',
                parameters=[
                    web_viewer_param,
                    {
                        'web_viewer.host': LaunchConfiguration('web_host'),
                        'web_viewer.port': ParameterValue(LaunchConfiguration('web_port'), value_type=int),
                    },
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        scan_topic_arg,
        imu_topic_arg,
        web_port_arg,
        web_host_arg,
        SetParameter(name='use_sim_time', value=ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)),
        container,
    ])
