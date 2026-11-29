"""Driver de la Orbbec DaBai DCW con lo que necesita el robot.

    ros2 launch amr_perception camera.launch.py

- Profundidad alineada a color (depth_registration): /camera/depth/image_raw queda en
  los pixeles de /camera/color/image_raw y se usa con el K de color.
- El driver publica camera_link -> camera_*_optical_frame; camera_link lo cuelga la
  URDF de arm_link_4 (camera.xacro), así que la cámara queda en el árbol del robot.
- 640x480 a 30 fps en color: suficiente para el tablero y la NCS1 (300x300), y no
  satura el USB ni la CPU de la NUC.

Driver: ros-jazzy-orbbec-camera (OrbbecSDK v2). No trae launch propio de la DCW
(solo dabai_dcw2), pero sus reglas udev sí la incluyen (0x0659 profundidad, 0x0559
color): se usa astra.launch.py, que es de la misma familia (protocolo OpenNI), y el
nodo abre la primera Orbbec que encuentre. Requiere las reglas udev instaladas:
    sudo cp /opt/ros/jazzy/share/orbbec_camera/udev/99-obsensor-libusb.rules /etc/udev/rules.d/
    sudo udevadm control --reload-rules && sudo udevadm trigger
(y reconectar la cámara). Otro launch: driver_launch:=...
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
        DeclareLaunchArgument('driver_launch', default_value='astra.launch.py'),
        DeclareLaunchArgument('color_width', default_value='640'),
        DeclareLaunchArgument('color_height', default_value='480'),
        DeclareLaunchArgument('color_fps', default_value='30'),
        DeclareLaunchArgument('depth_width', default_value='640'),
        DeclareLaunchArgument('depth_height', default_value='400'),
        DeclareLaunchArgument('depth_fps', default_value='30'),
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
