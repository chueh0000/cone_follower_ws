import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_share = get_package_share_directory('cone_follower_simulation')
    bridge_share = get_package_share_directory('fsds_ros2_bridge')

    bridge_launch_path = os.path.join(bridge_share, 'launch', 'fsds_ros2_bridge.launch.py')
    
    perception_share = get_package_share_directory('cone_follower_perception')
    perception_launch_path = os.path.join(perception_share, 'launch', 'simulation.launch.py')

    use_camera_viz = LaunchConfiguration('use_camera_viz')
    shadow_perception = LaunchConfiguration('shadow_perception')

    # Run perception in either full camera mode or shadow benchmark mode
    run_perception_expr = PythonExpression([
        "'", use_camera_viz, "' == 'true' or '", shadow_perception, "' == 'true'"
    ])
    # Run ground-truth track bridge in GT-only mode or shadow benchmark mode
    run_gt_bridge_expr = PythonExpression([
        "'", use_camera_viz, "' != 'true' or '", shadow_perception, "' == 'true'"
    ])
    # In shadow mode, isolate LocalMapNode output to /perception/local_map so GT drives the car
    perception_map_topic = PythonExpression([
        "'/perception/local_map' if '", shadow_perception, "' == 'true' else '/cones'"
    ])
    # Render shadow local map cones inside ConeValidationNode when /cones carries GT
    show_shadow_map_cones = PythonExpression([
        "'", shadow_perception, "' == 'true'"
    ])

    rviz_config_path = PythonExpression([
        "'", os.path.join(pkg_share, 'rviz', 'cameras.rviz'), "' if ('", 
        use_camera_viz, "' == 'true' or '", shadow_perception, "' == 'true') else '", 
        os.path.join(pkg_share, 'rviz', 'fsds_config.rviz'), "'"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_camera_viz',
            default_value='true',
            description='Use camera perception + camera-focused RViz config if true, else use ground-truth track'
        ),
        DeclareLaunchArgument(
            'shadow_perception',
            default_value='false',
            description='Drive on ground-truth cones while benchmarking camera perception in shadow mode'
        ),
        # FSDS ROS 2 Bridge (Including cameras)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bridge_launch_path)
        ),
        # Unified Perception + Local Map (Live Camera or Shadow Benchmark)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(perception_launch_path),
            launch_arguments={'output_cones_topic': perception_map_topic}.items(),
            condition=IfCondition(run_perception_expr)
        ),
        # FSDS Track Bridge (Ground Truth Simulator Map)
        Node(
            package='cone_follower_simulation',
            executable='fsds_track_bridge',
            name='fsds_track_bridge',
            output='screen',
            remappings=[
                ('/testing_only/track', '/fsds/testing_only/track')
            ],
            condition=IfCondition(run_gt_bridge_expr)
        ),
        # Ground-Truth Cone Validation Node (active whenever camera perception runs)
        Node(
            package='cone_follower_simulation',
            executable='cone_validation_node',
            name='cone_validation_node',
            output='screen',
            parameters=[
                {'raw_cones_topic': '/perception/cones'},
                {'map_cones_topic': perception_map_topic},
                {'gt_track_topic': '/fsds/testing_only/track'},
                {'odom_topic': '/fsds/testing_only/odom'},
                {'eval_max_range': 18.0},
                {'show_map_cones': ParameterValue(show_shadow_map_cones, value_type=bool)},
            ],
            condition=IfCondition(run_perception_expr)
        ),
        # Centerline Generator
        Node(
            package='cone_follower_planning',
            executable='centerline_generator_node',
            name='centerline_generator_node',
            output='screen',
            remappings=[
                ('/testing_only/odom', '/fsds/testing_only/odom')
            ]
        ),
        # Pure Pursuit Controller
        Node(
            package='cone_follower_control',
            executable='pure_pursuit_node',
            name='pure_pursuit_node',
            output='screen',
            remappings=[
                ('/testing_only/odom', '/fsds/testing_only/odom'),
                ('/control_command', '/fsds/control_command')
            ]
        ),
        # Visualization Node (Cone Markers + Vehicle TF from FSDS Odom)
        Node(
            package='cone_follower_simulation',
            executable='cone_visualization_node',
            name='cone_visualization_node',
            output='screen',
            parameters=[
                {'publish_odom_tf': True},
                {'odom_topic': '/fsds/testing_only/odom'},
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
        )
    ])
