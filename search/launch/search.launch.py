"""Whole search system: detector (Person 1) + search node (tour, tracker, geometry).

Start the warehouse first:
  ros2 launch gazeboenvs tb4_warehouse.launch.py
then:
  ros2 launch search search.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    conf = LaunchConfiguration('conf_threshold')
    rate = LaunchConfiguration('max_rate')
    max_range = LaunchConfiguration('max_range')
    min_det = LaunchConfiguration('min_detections')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('conf_threshold', default_value='0.4'),
        DeclareLaunchArgument('max_rate', default_value='4.0'),
        DeclareLaunchArgument('max_range', default_value='8.0'),
        DeclareLaunchArgument('min_detections', default_value='5'),

        Node(
            package='detector',
            executable='detector_node',
            name='person_detector',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'image_topic': '/rgbd_camera/image',
                'detections_topic': '/detections',
                'model': 'yolov8n.pt',
                'conf_threshold': ParameterValue(conf, value_type=float),
                'max_rate': ParameterValue(rate, value_type=float),
            }],
        ),

        Node(
            package='search',
            executable='search',
            # no name=: this process has two nodes (navigator, person_tracker)
            # and name= would rename both
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'detections_topic': '/detections',
                'depth_topic': '/rgbd_camera/depth_image',
                'camera_info_topic': '/rgbd_camera/camera_info',
                'merge_distance': 0.6,
                'track_merge_distance': 1.5,
                'max_range': ParameterValue(max_range, value_type=float),
                'min_detections': ParameterValue(min_det, value_type=int),
            }],
        ),
    ])
