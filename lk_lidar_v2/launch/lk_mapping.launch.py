from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = str(Path(get_package_share_directory('lk_lidar_v2'))/'config/lk_mapping.yaml')
    clock = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('web_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('web_port', default_value='8765'),
        Node(package='lk_lidar_v2', executable='map_view', output='screen',
             parameters=[clock, {'web_host': LaunchConfiguration('web_host'),
                                  'web_port': ParameterValue(LaunchConfiguration('web_port'), value_type=int)}]),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', output='screen',
             namespace='lk_map', name='slam_toolbox', parameters=[params,clock],
             remappings=[('pose','/lk_map/pose')])
    ])
