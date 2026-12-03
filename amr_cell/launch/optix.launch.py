"""Celda con FactoryTalk Optix (CELL_CONTRACT.md).

    ros2 launch amr_cell optix.launch.py                       # broker real de Optix
    ros2 launch amr_cell optix.launch.py sim:=true             # broker local, sin Optix
    ros2 launch amr_cell optix.launch.py navegacion_real:=true brazo_simulado:=false
    ros2 launch amr_cell optix.launch.py sim:=true broker_host:=192.168.3.16 broker_port:=1884

sim:=true: sin archivo de credenciales, al broker_host:broker_port (por defecto el broker
local del robot, 127.0.0.1:18883, el de llc_bridge), sin usuario. Sirve para el Optix
simulado (`ros2 run amr_cell optix_sim`) o para un broker de Optix sin contraseña.
Sin sim:=true, host, puerto y usuario salen de credentials_file.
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
        DeclareLaunchArgument('credentials_file', default_value='~/.config/tlaloc/optix.env'),
        DeclareLaunchArgument('topic_prefix', default_value='',
                              description="'' = AMR_ID de credentials_file (amr1, amr2)"),
        DeclareLaunchArgument('navegacion_real', default_value='false'),
        DeclareLaunchArgument('nav_manual', default_value='false',
                              description='true: teleop a cada zona + servicio optix_bridge/llegue'),
        DeclareLaunchArgument('brazo_simulado', default_value='true'),
        DeclareLaunchArgument('zonas_archivo', default_value='~/maps/zonas.yaml'),
        DeclareLaunchArgument('deteccion', default_value='true',
                              description='false = plan B: agarrar en pieza_fija sin cámara'),
        DeclareLaunchArgument('mesa_inicio_z', default_value='0.0',
                              description='m en base_footprint; 0 = mesa_z de zonas.yaml'),
        DeclareLaunchArgument('broker_host', default_value='127.0.0.1',
                              description='solo con sim:=true (sin credenciales)'),
        DeclareLaunchArgument('broker_port', default_value='18883'),
        Node(package='amr_cell', executable='optix_bridge', name='optix_bridge',
             output='screen',
             parameters=[cfg, {
                 'credentials_file': ParameterValue(creds, value_type=str),
                 'navegacion_real': ParameterValue(arg('navegacion_real'), value_type=bool),
                 'nav_manual': ParameterValue(arg('nav_manual'), value_type=bool),
                 'brazo_simulado': ParameterValue(arg('brazo_simulado'), value_type=bool),
                 'zonas_archivo': arg('zonas_archivo'),
                 'deteccion': ParameterValue(arg('deteccion'), value_type=bool),
                 'mesa_inicio_z': ParameterValue(arg('mesa_inicio_z'), value_type=float),
                 'topic_prefix': ParameterValue(arg('topic_prefix'), value_type=str),
                 'broker_host': arg('broker_host'),
                 'broker_port': ParameterValue(arg('broker_port'), value_type=int)}]),
    ])
