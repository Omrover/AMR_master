"""Nodos de la cámara eye-in-hand (el driver va aparte: camera.launch.py).

    ros2 launch amr_perception perception.launch.py                  # object_localizer (tag)
    ros2 launch amr_perception perception.launch.py handeye:=true    # + calibración
    ros2 launch amr_perception perception.launch.py continuous:=true # prueba con cinta
    ros2 launch amr_perception perception.launch.py source:=detections                  # red, NCS1
    ros2 launch amr_perception perception.launch.py source:=detections backend:=opencv  # red, CPU

Con source:=detections también arranca el nodo detector (detector:=auto). Con
backend:=ncs hay que arrancar antes el servidor de la NCS1 en otra terminal:
`ros2 run amr_perception ncs_server_docker`.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare('amr_perception'), 'config',
                                'perception.yaml'])
    arg = LaunchConfiguration
    run_detector = PythonExpression([
        "'", arg('detector'), "' == 'true' or ('", arg('detector'), "' == 'auto' and '",
        arg('source'), "' == 'detections')"])
    return LaunchDescription([
        DeclareLaunchArgument('handeye', default_value='false'),
        DeclareLaunchArgument('localizer', default_value='true'),
        DeclareLaunchArgument('source', default_value='tag', description='tag | detections'),
        DeclareLaunchArgument('continuous', default_value='false'),
        DeclareLaunchArgument('detector', default_value='auto', description='auto | true | false'),
        DeclareLaunchArgument('backend', default_value='ncs', description='ncs | opencv'),
        Node(package='amr_perception', executable='handeye', name='handeye',
             parameters=[cfg], output='screen', condition=IfCondition(arg('handeye'))),
        Node(package='amr_perception', executable='object_localizer', name='object_localizer',
             parameters=[cfg, {'source': arg('source'),
                               'continuous': ParameterValue(arg('continuous'), value_type=bool)}],
             output='screen', condition=IfCondition(arg('localizer'))),
        Node(package='amr_perception', executable='detector', name='detector',
             parameters=[cfg, {'backend': arg('backend')}],
             output='screen', condition=IfCondition(run_detector)),
    ])
