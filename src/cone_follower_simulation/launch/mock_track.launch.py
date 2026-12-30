import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('cone_follower_simulation')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'fsds_config.rviz')
    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz 2 if true'
        ),
        # Mock Track Publisher (Cones + Static Mock Vehicle Odom)
        Node(
            package='cone_follower_simulation',
            executable='mock_track_publisher',
            name='mock_track_publisher',
            output='screen',
            remappings=[
                ('/testing_only/odom', '/fsds/testing_only/odom')
            ],
        ),
        # Centerline Generator (Planning)
        Node(
            package='cone_follower_planning',
            executable='centerline_generator_node',
            name='centerline_generator_node',
            output='screen',
            remappings=[
                ('/testing_only/odom', '/fsds/testing_only/odom')
            ],
        ),
        # Visualization Node (Cone Markers + Mock Vehicle TF)
        Node(
            package='cone_follower_simulation',
            executable='cone_visualization_node',
            name='cone_visualization_node',
            output='screen',
            parameters=[
                {'publish_odom_tf': True},
                {'odom_topic': '/fsds/testing_only/odom'},
                {'tf_child_frame': 'fsds/FSCar'},
            ],
        ),
        # Static Transform Publisher (world -> fsds/map)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--yaw', '0', '--pitch', '0', '--roll', '0',
                '--frame-id', 'world', '--child-frame-id', 'fsds/map'
            ],
            output='screen',
        ),
        # RViz 2
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_path],
            output='screen',
            condition=IfCondition(use_rviz),
        ),
    ])
