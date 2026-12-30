import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('cone_follower_perception')
    yolo_model_path = os.path.join(pkg_share, 'weights', 'yolov8n_fsoco.pt')
    output_cones_topic = LaunchConfiguration('output_cones_topic')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'output_cones_topic',
            default_value='/cones',
            description='Output topic for LocalMapNode accumulated cones (use /perception/local_map in shadow validation mode)'
        ),
        Node(
            package='cone_follower_perception',
            executable='unified_perception_node',
            name='unified_perception_node',
            output='screen',
            parameters=[
                {'target_frame': 'fsds/FSCar'}, # FSDS vehicle body frame
                {'confidence_threshold': 0.5},
                {'yolo_model_path': yolo_model_path},
                {'depth_is_perspective': True}, # FSDS ImageType 2 returns Euclidean ray distance
                {'horizontal_fov_deg': 120.0},  # Match tools/FSDS/settings.json FOV_Degrees
                {'max_range': 18.0},
                {'sync_slop': 0.1},
            ],
            remappings=[
                ('/camera/rgb/image_rect_color', '/fsds/cam1/image_color'),
                ('/camera/depth/depth_registered', '/fsds/depth_cam/image_color'),
                ('/camera/rgb/camera_info', '/fsds/cam1/camera_info'),
                ('/cones', '/perception/cones'),
            ]
        ),
        Node(
            package='cone_follower_perception',
            executable='local_map_node',
            name='local_map_node',
            output='screen',
            parameters=[
                {'vehicle_frame': 'fsds/FSCar'},
                {'global_frame': 'fsds/map'},
                {'merge_distance': 1.5},
                {'prune_distance_behind': 15.0},
                {'min_observations': 2},
                {'output_in_global_frame': True},
            ],
            remappings=[
                ('/odom', '/fsds/testing_only/odom'),
                ('/cones', output_cones_topic),
            ]
        )
    ])
