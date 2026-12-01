"""Celda con FactoryTalk Optix (CELL_CONTRACT.md).

    ros2 launch amr_cell optix.launch.py                       # broker real de Optix
    ros2 launch amr_cell optix.launch.py sim:=true             # broker local, sin Optix
    ros2 launch amr_cell optix.launch.py navegacion_real:=true brazo_simulado:=false

sim:=true usa el broker local del robot (127.0.0.1:18883, el de llc_bridge) sin
credenciales; los comandos se mandan con `ros2 run amr_cell optix_sim`.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arg = LaunchConfiguration
    cfg = PathJoinSubstitution([FindPackageShare('amr_cell'), 'config', 'optix.yaml'])
    creds = PythonExpression(["'' if '", arg('sim'), "' == 'true' else '",
                              arg('credentials_file'), "'"])
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false',
                              description='true: broker local sin credenciales'),
        DeclareLaunchArgument('credentials_file', default_value='~/.config/omrover/optix.env'),
        DeclareLaunchArgument('navegacion_real', default_value='false'),
        DeclareLaunchArgument('brazo_simulado', default_value='true'),
        DeclareLaunchArgument('zonas_archivo', default_value='~/maps/zonas.yaml'),
        Node(package='amr_cell', executable='optix_bridge', name='optix_bridge',
             output='screen',
             parameters=[cfg, {
                 'credentials_file': ParameterValue(creds, value_type=str),
                 'navegacion_real': ParameterValue(arg('navegacion_real'), value_type=bool),
                 'brazo_simulado': ParameterValue(arg('brazo_simulado'), value_type=bool),
                 'zonas_archivo': arg('zonas_archivo')}]),
    ])
