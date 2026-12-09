
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    conf = LaunchConfiguration('conf')
    rate = LaunchConfiguration('max_rate')
    max_range = LaunchConfiguration('max_range')
    min_det = LaunchConfiguration('min_detections')

    return LaunchDescription([
        DeclareLaunchArgument('conf', default_value='0.4'),
        DeclareLaunchArgument('max_rate', default_value='4.0'),
        DeclareLaunchArgument('max_range', default_value='8.0'),
        DeclareLaunchArgument('min_detections', default_value='3'),

        Node(package='detector', executable='detector_node', name='person_detector',
             output='screen',
             parameters=[{'use_sim_time': True,
                          'conf_threshold': ParameterValue(conf, value_type=float),
                          'max_rate': ParameterValue(rate, value_type=float), 'imgsz': 640}]),

        Node(package='search', executable='person_tracker_node', name='person_tracker',
             output='screen',
             parameters=[{'use_sim_time': True,
                          'max_range': ParameterValue(max_range, value_type=float),
                          'min_detections': ParameterValue(min_det, value_type=int)}]),
    ])
