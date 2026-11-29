"""Driver de la Orbbec DaBai DCW con lo que necesita el robot.

    ros2 launch amr_perception camera.launch.py

- Profundidad alineada a color (depth_registration): /camera/depth/image_raw queda en
  los pixeles de /camera/color/image_raw y se usa con el K de color.
- El driver publica camera_link -> camera_*_optical_frame; camera_link lo cuelga la
  URDF de arm_link_4 (camera.xacro), así que la cámara queda en el árbol del robot.
- 640x360 a 10 fps: los defaults del launch de la DCW, que seguro arrancan. Para
  subirlos, ver `ros2 run orbbec_camera list_camera_profile_mode_node`.

Driver: OrbbecSDK_ROS2 rama `main` (v1.5, OrbbecSDK 1.10), compilado en ~/orbbec_ws.
El ros-jazzy-orbbec-camera de apt es la v2 y NO enumera la DCW original (su sensor de
profundidad no tiene número de serie USB: "Failed to query USB device serial number",
0 dispositivos). Las reglas udev del paquete de apt sí la cubren (0x0659, 0x0559).
Orden de source: /opt/ros/jazzy -> ~/orbbec_ws/install -> ~/amr_ws/install, para que
la v1 tape a la de apt (mismo nombre de paquete).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('driver_pkg', default_value='orbbec_camera'),
        DeclareLaunchArgument('driver_launch', default_value='dabai_dcw.launch.py'),
        DeclareLaunchArgument('color_width', default_value='640'),
        DeclareLaunchArgument('color_height', default_value='360'),
        DeclareLaunchArgument('color_fps', default_value='10'),
        DeclareLaunchArgument('depth_width', default_value='640'),
        DeclareLaunchArgument('depth_height', default_value='360'),
        DeclareLaunchArgument('depth_fps', default_value='10'),
        DeclareLaunchArgument('point_cloud', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare(arg('driver_pkg')), 'launch', arg('driver_launch')])),
            launch_arguments={
                'camera_name': 'camera',
                'depth_registration': 'true',
                'color_width': arg('color_width'),
                'color_height': arg('color_height'),
                'color_fps': arg('color_fps'),
                'depth_width': arg('depth_width'),
                'depth_height': arg('depth_height'),
                'depth_fps': arg('depth_fps'),
                'enable_point_cloud': arg('point_cloud'),
                'enable_colored_point_cloud': 'false',
                'publish_tf': 'true',
            }.items()),
    ])
