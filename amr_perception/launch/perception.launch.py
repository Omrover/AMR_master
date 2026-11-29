"""Nodos de la cámara eye-in-hand (el driver va aparte: camera.launch.py).

    ros2 launch amr_perception perception.launch.py                  # object_localizer
    ros2 launch amr_perception perception.launch.py handeye:=true    # + calibración
    ros2 launch amr_perception perception.launch.py continuous:=true # prueba con cinta
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare('amr_perception'), 'config',
                                'perception.yaml'])
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('handeye', default_value='false'),
        DeclareLaunchArgument('localizer', default_value='true'),
        DeclareLaunchArgument('source', default_value='tag'),
        DeclareLaunchArgument('continuous', default_value='false'),
        Node(package='amr_perception', executable='handeye', name='handeye',
             parameters=[cfg], output='screen', condition=IfCondition(arg('handeye'))),
        Node(package='amr_perception', executable='object_localizer', name='object_localizer',
             parameters=[cfg, {'source': arg('source'),
                               'continuous': ParameterValue(arg('continuous'), value_type=bool)}],
             output='screen', condition=IfCondition(arg('localizer'))),
    ])
