"""Todo el robot para la celda, en orden y con un solo comando.

    ros2 launch amr_cell celda_completa.launch.py                         # K3: navegar
    ros2 launch amr_cell celda_completa.launch.py brazo_simulado:=false   # K4/K5: ciclo real
    ros2 launch amr_cell celda_completa.launch.py celda:=optix brazo_simulado:=false  # HMI

Antes, en OTRA terminal (pide sudo), la NCS1 para el detector:
    ros2 run amr_perception ncs_server_docker --model ~/amr_models/piezas.xml
Y para mandar comandos sin el HMI (con celda:=sim):
    ros2 run amr_cell optix_sim

Orden (s): 0 bridge + broker del robot · 3 LiDAR y cámara · 6 localización con `mapa`
· 9 Nav2 y RViz · 12 brazo (arm_server + MoveIt) · 15 detector y localizador · 18 celda.
Cada parte escribe su salida completa en ~/.ros/log/<fecha>/<parte>-*.log; en la terminal
solo habla cell_monitor: qué ya está listo, fallas del MCU, batería, localización, pasos
de la rutina y los WARN/ERROR de cualquier nodo (sin repetir), con pistas.

Argumentos:
  mapa              ~/maps/final.yaml
  zonas             ~/maps/zonas.yaml (cell_teach)
  celda             sim (broker local + optix_sim) | optix (broker de Optix, credenciales)
  navegacion_real   true
  brazo_simulado    true   (false para K4/K5)
  percepcion        true   (detector NCS1 + localizador)
  backend           ncs    (opencv = el mismo modelo en el CPU)
  rviz              true
  require_grasp     true
  deteccion         true   (false = plan B: agarrar en pieza_fija de optix.yaml, sin cámara)
  mesa_inicio_z     0.0    (m; 0 = la de ~/maps/zonas.yaml)
  nav_manual        false  (true = navegación asistida: teleop a cada zona y
                            ros2 service call /optix_bridge/llegue std_srvs/srv/Trigger)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def part(name, cmd, delay, condition=None):
    """Un launch hijo con su salida al log (no a la terminal), arrancado a los `delay` s."""
    proc = ExecuteProcess(cmd=cmd, name=name, output='log', sigterm_timeout='8',
                          sigkill_timeout='4', condition=condition)
    return TimerAction(period=float(delay), actions=[proc]) if delay else proc


def generate_launch_description():
    arg = LaunchConfiguration
    sim_broker = PythonExpression(["'true' if '", arg('celda'), "' == 'sim' else 'false'"])
    rviz_cfg = PathJoinSubstitution([FindPackageShare('amr_navigation'), 'rviz', 'nav.rviz'])
    return LaunchDescription([
        DeclareLaunchArgument('mapa', default_value=os.path.expanduser('~/maps/final.yaml')),
        DeclareLaunchArgument('zonas', default_value=os.path.expanduser('~/maps/zonas.yaml')),
        DeclareLaunchArgument('celda', default_value='sim',
                              description='sim: broker local + optix_sim; optix: HMI real'),
        DeclareLaunchArgument('navegacion_real', default_value='true'),
        DeclareLaunchArgument('brazo_simulado', default_value='true'),
        DeclareLaunchArgument('percepcion', default_value='true'),
        DeclareLaunchArgument('backend', default_value='ncs'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('require_grasp', default_value='true'),
        DeclareLaunchArgument('deteccion', default_value='true'),
        DeclareLaunchArgument('mesa_inicio_z', default_value='0.0'),
        DeclareLaunchArgument('nav_manual', default_value='false'),
        LogInfo(msg=['celda_completa: mapa ', arg('mapa'), ', zonas ', arg('zonas'),
                     ', celda ', arg('celda'), ', brazo_simulado ', arg('brazo_simulado'),
                     '. Logs de cada parte en ~/.ros/log; aquí habla cell_monitor.']),

        Node(package='amr_cell', executable='cell_monitor', name='cell_monitor',
             output='screen', emulate_tty=True,
             parameters=[{'percepcion': ParameterValue(arg('percepcion'), value_type=bool)}]),

        part('bridge', ['ros2', 'launch', 'amr_bringup', 'llc_bridge.launch.py',
                        'broker:=real'], 0),
        part('lidar', ['ros2', 'launch', 'amr_bringup', 'lidar.launch.py'], 3),
        part('camara', ['ros2', 'launch', 'amr_perception', 'camera.launch.py'], 3),
        part('localizacion', ['ros2', 'launch', 'amr_navigation', 'localization.launch.py',
                              ['map:=', arg('mapa')]], 6),
        part('nav2', ['ros2', 'launch', 'amr_navigation', 'navigation.launch.py'], 9),
        part('rviz', ['rviz2', '-d', rviz_cfg], 9, IfCondition(arg('rviz'))),
        part('brazo', ['ros2', 'launch', 'amr_arm_control', 'arm_server.launch.py',
                       ['require_grasp:=', arg('require_grasp')]], 12),
        part('percepcion', ['ros2', 'launch', 'amr_perception', 'perception.launch.py',
                            'source:=detections', ['backend:=', arg('backend')]], 15,
             IfCondition(arg('percepcion'))),
        part('celda', ['ros2', 'launch', 'amr_cell', 'optix.launch.py',
                       ['sim:=', sim_broker],
                       ['navegacion_real:=', arg('navegacion_real')],
                       ['brazo_simulado:=', arg('brazo_simulado')],
                       ['zonas_archivo:=', arg('zonas')],
                       ['deteccion:=', arg('deteccion')],
                       ['mesa_inicio_z:=', arg('mesa_inicio_z')],
                       ['nav_manual:=', arg('nav_manual')]], 18),
    ])
