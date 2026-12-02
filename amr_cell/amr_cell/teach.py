"""cell_teach: enseñar con el robot las posiciones fijas de la celda (en zonas.yaml).

    ros2 run amr_cell cell_teach zona INICIO          # pose actual del robot (map) = INICIO
    ros2 run amr_cell cell_teach mesa INICIO --scan   # altura de la mesa frente al robot
    ros2 run amr_cell cell_teach mesa UR3 --scan --x 0.50 --y 0.0   # y dónde dejar la pieza
    ros2 run amr_cell cell_teach ver                  # lo guardado y qué tan lejos está cada zona

`zona` promedia la TF map -> base_footprint ~1.5 s (el robot quieto y localizado).
`mesa` mide con la profundidad, con el brazo en scan (--scan lo lleva), la superficie
alrededor de (x, y) de base_footprint: queda en el MISMO marco que usa el brazo. No se
mide con cinta: el modelo y la cinta difieren (~6 cm, 1 dic 2026).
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
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    d = np.asarray(depth_m, dtype=np.float64)[::step, ::step]
    vv, uu = np.mgrid[0:d.shape[0], 0:d.shape[1]]
    vv, uu = vv * step, uu * step
    ok = np.isfinite(d) & (d > z_min) & (d < z_max)
    z = d[ok]
    if z.size < min_px:
        return None
    pc = np.stack([(uu[ok] - k[0, 2]) * z / k[0, 0], (vv[ok] - k[1, 2]) * z / k[1, 1], z], 1)
    pb = pc @ np.asarray(t_base_cam)[:3, :3].T + np.asarray(t_base_cam)[:3, 3]
    near = np.hypot(pb[:, 0] - center_xy[0], pb[:, 1] - center_xy[1]) < radius
    if near.sum() < min_px:
        return None
    zz = pb[near, 2]
    return (float(np.median(zz)), int(near.sum()),
            float(np.percentile(zz, 90) - np.percentile(zz, 10)))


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


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('que', choices=['zona', 'mesa', 'ver'])
    ap.add_argument('zona_nombre', nargs='?', default='', help='INICIO, UR3 o CARGA')
    ap.add_argument('--archivo', default='~/maps/zonas.yaml')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_footprint')
    ap.add_argument('--x', type=float, default=0.50, help='m en base_footprint (mesa)')
    ap.add_argument('--y', type=float, default=0.0)
    ap.add_argument('--radio', type=float, default=0.06, help='m alrededor de (x, y)')
    ap.add_argument('--scan', action='store_true', help='llevar el brazo a scan antes de medir')
    ap.add_argument('--depth-topic', default='/camera/depth/image_raw')
    ap.add_argument('--info-topic', default='/camera/color/camera_info')
    a = ap.parse_args(argv)
    name = a.zona_nombre.upper()
    if a.que != 'ver' and name not in optix.ZONES:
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
            r = surface_height(d, k, mat_from_tf(tf), (a.x, a.y), radius=a.radio)
            if r is not None:
                results.append(r)
        if not results:
            print(f'sin profundidad válida alrededor de ({a.x:.2f}, {a.y:.2f}) de '
                  f'{a.base_frame}: ¿el brazo está en scan y la mesa se ve? (una mesa '
                  'brillante o vista muy de lado sale sin profundidad)')
            return 1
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
