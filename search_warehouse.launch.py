from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    image_topic = LaunchConfiguration('image_topic')
    depth_topic = LaunchConfiguration('depth_topic')
    camera_info_topic = LaunchConfiguration('camera_info_topic')
    conf_threshold = LaunchConfiguration('conf_threshold')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('image_topic', default_value='/rgbd_camera/image'),
        DeclareLaunchArgument('depth_topic', default_value='/rgbd_camera/depth_image'),
        DeclareLaunchArgument('camera_info_topic', default_value='/rgbd_camera/camera_info'),
        DeclareLaunchArgument('conf_threshold', default_value='0.55'),

        Node(
            package='detector',
            executable='person_detector',
            name='person_detector',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'image_topic': image_topic,
                'detections_topic': '/person_detections',
                'model_path': 'yolov8n.pt',
                'conf_threshold': conf_threshold,
                'process_hz': 3.0,
            }],
        ),

        Node(
            package='search',
            executable='search_node',
            name='search_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'detections_topic': '/person_detections',
                'depth_topic': depth_topic,
                'camera_info_topic': camera_info_topic,
                'markers_topic': '/found_people_markers',
                'merge_radius': 0.6,
                'min_depth': 0.25,
                'max_depth': 10.0,
                'bbox_center_fraction': 0.45,
                'min_detections_confirm': 2,
            }],
        ),
    ])
