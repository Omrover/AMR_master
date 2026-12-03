"""cell_teach: enseñar con el robot las posiciones fijas de la celda (en zonas.yaml).

    ros2 run amr_cell cell_teach localizar            # corrige AMCL con el LiDAR (/initialpose)
    ros2 run amr_cell cell_teach localizar --pose 0 0 0   # robot en la marca de arranque
    ros2 run amr_cell cell_teach zona INICIO          # pose actual del robot (map) = INICIO
    ros2 run amr_cell cell_teach mesa INICIO --scan   # altura de la mesa al lado (-y) del robot
    ros2 run amr_cell cell_teach mesa UR3 --scan --x 0.14 --y -0.50   # y dónde dejar la pieza
    ros2 run amr_cell cell_teach ver                  # lo guardado y qué tan lejos está cada zona

`localizar` alinea un escaneo del LiDAR con el mapa cerca de la pose de AMCL (o de --pose) y,
si el ajuste es bueno, se la manda a AMCL por /initialpose. Usarlo con el robot quieto,
después de la 2D Pose Estimate o en vez de ella (robot en la marca de arranque: --pose 0 0 0).
Desde el 3 dic la scan mira al lado -y del robot (q1 = 90°): las mesas quedan a su derecha.

`zona` promedia la TF map -> base_footprint ~1.5 s (el robot quieto y localizado).
`mesa` mide con la profundidad, con el brazo en scan (--scan lo lleva), la superficie
alrededor de (x, y) de base_footprint: queda en el MISMO marco que usa el brazo. No se
mide con cinta: el modelo y la cinta difieren (~6 cm, 1 dic 2026).

Si la mesa es casi de la altura de la cámara (la del UR3), la cubierta se ve rasante y sale
sin profundidad: --borde toma la altura del canto (lo más alto de la cara vertical que la
cámara sí ve frente al robot). --z la pone a mano (m, en base_footprint).
"""
import argparse
import math
import os
import sys
import time

import numpy as np

from amr_cell import optix


def surface_height(depth_m, k, t_base_cam, center_xy, radius=0.06, z_min=0.15, z_max=2.0,
                   step=2, min_px=100):
    """Altura (z en el frame base) de la superficie alrededor de center_xy: mediana de los
    puntos de profundidad (m, imagen con su k) cuya xy en base cae a menos de radius.
    Devuelve (z, n_puntos, p90 - p10) o None si hay menos de min_px."""
    pb = _cloud(depth_m, k, t_base_cam, z_min, z_max, step)
    if len(pb) < min_px:
        return None
    near = np.hypot(pb[:, 0] - center_xy[0], pb[:, 1] - center_xy[1]) < radius
    if near.sum() < min_px:
        return None
    zz = pb[near, 2]
    return (float(np.median(zz)), int(near.sum()),
            float(np.percentile(zz, 90) - np.percentile(zz, 10)))


def _cloud(depth_m, k, t_base_cam, z_min, z_max, step):
    """Imagen de profundidad (m) -> puntos válidos en el frame base (N x 3)."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    d = np.asarray(depth_m, dtype=np.float64)[::step, ::step]
    vv, uu = np.mgrid[0:d.shape[0], 0:d.shape[1]]
    vv, uu = vv * step, uu * step
    ok = np.isfinite(d) & (d > z_min) & (d < z_max)
    z = d[ok]
    pc = np.stack([(uu[ok] - k[0, 2]) * z / k[0, 0], (vv[ok] - k[1, 2]) * z / k[1, 1], z], 1)
    return pc @ np.asarray(t_base_cam)[:3, :3].T + np.asarray(t_base_cam)[:3, 3]


def edge_height(depth_m, k, t_base_cam, y0=0.0, half_width=0.06, x_max=1.0, step=2,
                min_px=100):
    """Altura de la cubierta por su canto: entre los puntos frente al robot (|y - y0| <
    half_width, 0.15 < x < x_max) toma la cara más cercana (x del percentil 5 + 3 cm) y
    devuelve (z del percentil 97 de esa cara, n_puntos, x del canto, alto visto de la cara)
    o None si hay menos de min_px."""
    pb = _cloud(depth_m, k, t_base_cam, 0.15, 3.0, step)
    sel = (np.abs(pb[:, 1] - y0) < half_width) & (pb[:, 0] > 0.15) & (pb[:, 0] < x_max)
    if sel.sum() < min_px:
        return None
    x_edge = float(np.percentile(pb[sel, 0], 5))
    face = sel & (pb[:, 0] < x_edge + 0.03)
    if face.sum() < min_px:
        return None
    z = pb[face, 2]
    return (float(np.percentile(z, 97)), int(face.sum()), x_edge,
            float(np.percentile(z, 97) - np.percentile(z, 3)))


def depth_to_m(msg):
    """sensor_msgs/Image 16UC1 (mm) o 32FC1 (m) -> numpy en m."""
    if msg.encoding in ('16UC1', 'mono16'):
        a = np.frombuffer(bytes(msg.data), dtype=np.uint16)
        return a.reshape(msg.height, msg.step // 2)[:, :msg.width].astype(np.float64) * 0.001
    if msg.encoding == '32FC1':
        a = np.frombuffer(bytes(msg.data), dtype=np.float32)
        return a.reshape(msg.height, msg.step // 4)[:, :msg.width].astype(np.float64)
    raise ValueError(f'codificación de profundidad no soportada: {msg.encoding}')


def mat_from_tf(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


def localize_cmd(node, buf, spin, a):
    """cell_teach localizar: ver/corregir la pose de AMCL con el LiDAR."""
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformException

    from amr_cell import relocalize as rl

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    maps, scans = [], []
    node.create_subscription(OccupancyGrid, '/map', maps.append, latched)
    node.create_subscription(LaserScan, a.scan_topic, scans.append, qos_profile_sensor_data)
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    end = time.monotonic() + 8.0
    while (not maps or len(scans) < 3) and time.monotonic() < end:
        spin(0.1)
    if not maps or not scans:
        print(f'sin /map o {a.scan_topic} en 8 s (¿localization.launch y el LiDAR?)')
        return 1
    spin(0.5)                        # que la TF alcance al último escaneo
    tb, err = None, None
    for scan in reversed(scans[-10:]):
        try:
            tl = buf.lookup_transform(a.base_frame, scan.header.frame_id, Time())
            tb = buf.lookup_transform(a.map_frame, a.base_frame,
                                      Time.from_msg(scan.header.stamp))
            break
        except TransformException as e:
            err = e
    if tb is None:
        print(f'sin TF para el escaneo: {err}')
        return 1
    q = tl.transform.rotation
    laser = (tl.transform.translation.x, tl.transform.translation.y,
             math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    q = tb.transform.rotation
    amcl = (tb.transform.translation.x, tb.transform.translation.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    prior = amcl if a.pose is None else (a.pose[0], a.pose[1], math.radians(a.pose[2]))
    pts = rl.scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                         scan.range_max, laser)
    m = rl.MapMatcher.from_msg(maps[-1])
    res = m.match(pts, prior, a.ventana, a.grados)
    x, y, yaw = res['pose']
    dx, dy, d, dyaw = rl.correction(amcl, res['pose'])
    print(f'AMCL:  ({amcl[0]:.3f}, {amcl[1]:.3f}, {math.degrees(amcl[2]):.1f}°)  '
          f'{res["prior_inliers"] * 100:.0f} % de los puntos sobre el mapa'
          if a.pose is None else f'buscando cerca de {a.pose}')
    print(f'LiDAR: ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f}°)  '
          f'{res["inliers"] * 100:.0f} % de los puntos sobre el mapa')
    print(f'diferencia con AMCL: {d * 100:.1f} cm, {dyaw:+.1f}°')
    ok, why = rl.verdict(res)
    if not ok:
        print(f'no corrijo: {why}')
        return 1
    if a.solo_ver:
        return 0
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = a.map_frame
    msg.header.stamp = scan.header.stamp
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.03 ** 2
    cov[35] = math.radians(2.0) ** 2
    msg.pose.covariance = cov
    end = time.monotonic() + 3.0
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        spin(0.1)
    pub.publish(msg)
    spin(0.5)
    print('AMCL corregido (/initialpose)')
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('que', choices=['zona', 'mesa', 'ver', 'localizar'])
    ap.add_argument('zona_nombre', nargs='?', default='', help='INICIO, UR3 o CARGA')
    ap.add_argument('--archivo', default='~/maps/zonas.yaml')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_footprint')
    ap.add_argument('--x', type=float, default=0.14, help='m en base_footprint (mesa)')
    ap.add_argument('--y', type=float, default=-0.50, help='m (la scan mira a -y)')
    ap.add_argument('--radio', type=float, default=0.06, help='m alrededor de (x, y)')
    ap.add_argument('--scan', action='store_true', help='llevar el brazo a scan antes de medir')
    ap.add_argument('--borde', action='store_true',
                    help='mesa: altura del canto (cubierta rasante, sin profundidad)')
    ap.add_argument('--z', type=float, default=None,
                    help='mesa: mesa_z a mano (m en base_footprint), sin medir')
    ap.add_argument('--depth-topic', default='/camera/depth/image_raw')
    ap.add_argument('--info-topic', default='/camera/color/camera_info')
    ap.add_argument('--pose', type=float, nargs=3, default=None, metavar=('X', 'Y', 'YAW_DEG'),
                    help='localizar: buscar cerca de esta pose (map) en vez de la de AMCL')
    ap.add_argument('--ventana', type=float, default=0.30, help='localizar: ± m')
    ap.add_argument('--grados', type=float, default=12.0, help='localizar: ± grados')
    ap.add_argument('--solo-ver', action='store_true', help='localizar: no publicar')
    ap.add_argument('--scan-topic', default='/scan_filtered')
    a = ap.parse_args(argv)
    name = a.zona_nombre.upper()
    if a.que not in ('ver', 'localizar') and name not in optix.ZONES:
        ap.error(f'zona: una de {", ".join(optix.ZONES)}')

    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init()
    node = Node('cell_teach')
    buf = Buffer(cache_time=Duration(seconds=10.0))
    TransformListener(buf, node, spin_thread=False)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def robot_pose():
        tf = buf.lookup_transform(a.map_frame, a.base_frame, Time())
        age = (node.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw, age

    rc = 0
    try:
        spin(2.0)                    # que el buffer de TF tenga ~2 s de las dos cadenas
        if a.que == 'localizar':
            return localize_cmd(node, buf, spin, a)
        if a.que == 'ver':
            st = optix.read_stations(a.archivo)
            rx = None
            for _ in range(20):
                try:
                    rx, ry, ryaw, _ = robot_pose()
                    break
                except TransformException:
                    spin(0.1)
            print(f'{os.path.expanduser(a.archivo)}:')
            for z in optix.ZONES:
                s = st.get(z) or {}
                pose = s.get('pose')
                txt = (f'({pose[0]:.3f}, {pose[1]:.3f}, {math.degrees(pose[2]):.1f}°)'
                       if pose else 'sin pose')
                if pose and rx is not None:
                    txt += f'  robot a {math.hypot(pose[0] - rx, pose[1] - ry) * 100:.0f} cm'
                print(f'  {z:7s} {txt}  mesa_z={s.get("mesa_z")}  dejar={s.get("dejar")}')
            return 0

        if a.que == 'zona':
            xs, ys, ss, cs = [], [], [], []
            err = None
            end = time.monotonic() + 6.0
            while len(xs) < 15 and time.monotonic() < end:
                spin(0.1)
                try:
                    x, y, yaw, age = robot_pose()
                except TransformException as e:
                    err = e                  # p. ej. extrapolación al arrancar: reintentar
                    continue
                if age > 2.0:
                    print(f'la localización tiene {age:.1f} s de vieja: ¿corre AMCL/slam?')
                    return 1
                xs.append(x)
                ys.append(y)
                ss.append(math.sin(yaw))
                cs.append(math.cos(yaw))
            if len(xs) < 5:
                print(f'sin TF {a.map_frame} -> {a.base_frame} estable en 6 s: {err}')
                return 1
            x, y = float(np.mean(xs)), float(np.mean(ys))
            yaw = math.atan2(float(np.mean(ss)), float(np.mean(cs)))
            spread = max(math.hypot(px - x, py - y) for px, py in zip(xs, ys))
            if spread > 0.02:
                print(f'aviso: la pose se movió {spread * 100:.1f} cm mientras medía')
            zone = optix.write_station(a.archivo, name, x=x, y=y, yaw_deg=math.degrees(yaw))
            print(f'{name}: {zone} -> {os.path.expanduser(a.archivo)}')
            return 0

        # mesa
        if a.z is not None:
            fields = {'mesa_z': a.z}
            if name == 'UR3':
                fields['dejar'] = [a.x, a.y]
            zone = optix.write_station(a.archivo, name, **fields)
            print(f'{name}: {zone} -> {os.path.expanduser(a.archivo)} (mesa_z a mano)')
            return 0
        from sensor_msgs.msg import CameraInfo, Image
        if a.scan:
            from rclpy.action import ActionClient
            from amr_interfaces.action import MoveArm
            cli = ActionClient(node, MoveArm, 'move_arm')
            if not cli.wait_for_server(timeout_sec=5.0):
                print('sin la acción move_arm (¿arm_server?)')
                return 1
            fut = cli.send_goal_async(MoveArm.Goal(mode=MoveArm.Goal.NAMED, named_pose='scan',
                                                   velocity_scale=0.5))
            rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
            gh = fut.result()
            if gh is None or not gh.accepted:
                print('move_arm scan: rechazado')
                return 1
            res = gh.get_result_async()
            rclpy.spin_until_future_complete(node, res, timeout_sec=60.0)
            if res.result() is None or not res.result().result.success:
                print('move_arm scan falló')
                return 1
            spin(1.5)
        info, depths = [], []
        node.create_subscription(CameraInfo, a.info_topic, lambda m: info.append(m), 10)
        node.create_subscription(Image, a.depth_topic, lambda m: depths.append(m),
                                 qos_profile_sensor_data)
        end = time.monotonic() + 8.0
        while (not info or len(depths) < 5) and time.monotonic() < end:
            spin(0.1)
        if not info or not depths:
            print(f'sin {a.info_topic} o {a.depth_topic} (¿camera.launch?)')
            return 1
        ci = info[-1]
        results = []
        for msg in depths[-5:]:
            d = depth_to_m(msg)
            k = np.array(ci.k, dtype=np.float64).reshape(3, 3)
            k[0, :] *= d.shape[1] / float(ci.width)
            k[1, :] *= d.shape[0] / float(ci.height)
            try:
                tf = buf.lookup_transform(a.base_frame, msg.header.frame_id,
                                          Time.from_msg(msg.header.stamp),
                                          timeout=Duration(seconds=0.5))
            except TransformException:
                try:
                    tf = buf.lookup_transform(a.base_frame, msg.header.frame_id, Time())
                except TransformException as e:
                    print(f'sin TF {a.base_frame} <- {msg.header.frame_id}: {e}')
                    continue
            if a.borde:
                r = edge_height(d, k, mat_from_tf(tf), y0=a.y, half_width=a.radio)
            else:
                r = surface_height(d, k, mat_from_tf(tf), (a.x, a.y), radius=a.radio)
            if r is not None:
                results.append(r)
        if not results:
            if a.borde:
                print('no se ve el canto de la mesa frente al robot (¿brazo en scan?)')
            else:
                print(f'sin profundidad válida alrededor de ({a.x:.2f}, {a.y:.2f}) de '
                      f'{a.base_frame}: ¿el brazo está en scan y la mesa se ve? (una mesa '
                      'brillante o vista de lado sale sin profundidad; si la mesa es casi '
                      'de la altura de la cámara, usar --borde)')
            return 1
        if a.borde:
            z = float(np.median([r[0] for r in results]))
            x_edge = float(np.median([r[2] for r in results]))
            tall = float(np.median([r[3] for r in results]))
            print(f'canto de la mesa en x = {x_edge:.3f}: cubierta a z = {z:.3f} m en '
                  f'{a.base_frame} (cara vista de {tall * 100:.0f} cm)')
            if tall < 0.02:
                print('aviso: la cara vista mide menos de 2 cm: ¿es el canto de la mesa?')
            if name == 'UR3' and a.x < x_edge + 0.04:
                print(f'aviso: dejar en x = {a.x:.2f} queda a menos de 4 cm del canto')
            fields = {'mesa_z': z}
            if name == 'UR3':
                fields['dejar'] = [a.x, a.y]
            zone = optix.write_station(a.archivo, name, **fields)
            print(f'{name}: {zone} -> {os.path.expanduser(a.archivo)}')
            return 0
        z = float(np.median([r[0] for r in results]))
        n = int(np.median([r[1] for r in results]))
        spread = float(np.median([r[2] for r in results]))
        print(f'mesa en ({a.x:.2f}, {a.y:.2f}): z = {z:.3f} m en {a.base_frame} '
              f'({n} puntos, p10-p90 {spread * 1000:.0f} mm)')
        if spread > 0.02:
            print('aviso: la superficie no es plana ahí (¿un objeto o el borde de la mesa?)')
        fields = {'mesa_z': z}
        if name == 'UR3':
            fields['dejar'] = [a.x, a.y]
        zone = optix.write_station(a.archivo, name, **fields)
        print(f'{name}: {zone} -> {os.path.expanduser(a.archivo)}')
    except KeyboardInterrupt:
        rc = 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
