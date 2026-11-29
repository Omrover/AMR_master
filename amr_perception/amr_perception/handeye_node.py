"""Calibración hand-eye (eye-in-hand) con un tablero ChArUco fijo, y prueba PnP.

Siempre que ve el tablero publica:
  ~/board_pose    PoseStamped del CENTRO del tablero en report_frame (base_footprint),
                  con la calibración que tenga la URDF en ese momento. Es la prueba PnP:
                  compárala con lo que mides con cinta.
  ~/debug_image   la imagen con las esquinas y los ejes del tablero.

Servicios (std_srvs/Trigger), con el brazo QUIETO y la base sin moverse:
  ~/capture  guarda una muestra: base_frame -> hand_frame (TF) + tablero en la cámara.
  ~/solve    calibra (cv2.calibrateHandEye, el mejor de 5 métodos), dice qué tan quieto
             queda el tablero entre muestras y escribe output_file con los valores
             nuevos de camera_mount_xyz / camera_mount_rpy para params.xacro.
  ~/clear    borra las muestras.

handeye_sequence mueve el brazo por una lista de poses y llama a capture y solve.
"""
import math
import os
import threading
import time

import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from amr_perception import geometry as g
from amr_perception.board import Board

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


def pose_msg(t, frame, stamp):
    m = PoseStamped()
    m.header.frame_id = frame
    m.header.stamp = stamp
    m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in t[:3, 3])
    q = g.matrix_to_quat(t[:3, :3])
    m.pose.orientation.x, m.pose.orientation.y = q[0], q[1]
    m.pose.orientation.z, m.pose.orientation.w = q[2], q[3]
    return m


def fmt(v, nd=4):
    return '"' + ' '.join(f'{x:.{nd}f}' for x in v) + '"'


class HandEye(Node):

    def __init__(self):
        super().__init__('handeye')
        d = self.declare_parameter
        d('image_topic', '/camera/color/image_raw')
        d('camera_info_topic', '/camera/color/camera_info')
        d('base_frame', 'base_link')          # fijo respecto al tablero durante la captura
        d('hand_frame', 'arm_link_4')         # donde va atornillada la cámara
        d('mount_frame', 'camera_mount_link')  # lo que se calibra (params.xacro)
        d('report_frame', 'base_footprint')   # para la prueba PnP con cinta
        d('squares_x', 7)
        d('squares_y', 5)
        d('square_size', 0.035)                # MEDIDO en la hoja impresa
        d('marker_size', 0.026)
        d('dictionary', 'DICT_4X4_50')
        d('min_corners', 12)
        d('max_reproj_px', 1.5)
        d('max_rate_hz', 5.0)
        d('output_file', os.path.expanduser('~/handeye_result.yaml'))
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        self.board = Board(p('squares_x'), p('squares_y'), p('square_size'),
                           p('marker_size'), p('dictionary'))
        self.bridge = CvBridge()
        self.k = self.dist = None
        self.last_t = 0.0
        self.lock = threading.Lock()
        self.latest = None          # (stamp, frame_id, T_cam_board, n, err, llegada)
        self.samples = []           # (T_base_hand, T_cam_board, n, err)
        self.optical_frame = None

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pub_pose = self.create_publisher(PoseStamped, '~/board_pose', 10)
        self.pub_dbg = self.create_publisher(Image, '~/debug_image', 1)
        latest_only = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(CameraInfo, p('camera_info_topic'), self.on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, p('image_topic'), self.on_image, latest_only)
        srv = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, '~/capture', self.on_capture, callback_group=srv)
        self.create_service(Trigger, '~/solve', self.on_solve, callback_group=srv)
        self.create_service(Trigger, '~/clear', self.on_clear, callback_group=srv)
        self.get_logger().info(
            f'tablero ChArUco {p("squares_x")}x{p("squares_y")}, cuadro '
            f'{1000 * p("square_size"):.1f} mm: {p("hand_frame")} -> cámara')

    # ------------------------------------------------------------ imagen

    def on_info(self, msg):
        self.k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist = np.array(msg.d if len(msg.d) else [0.0] * 5, dtype=np.float64)

    def lookup(self, target, source, stamp=None):
        """TF target <- source (4x4) en stamp, o la última si no alcanza."""
        for when in ([stamp] if stamp is not None else []) + [Time()]:
            try:
                tf = self.tf_buffer.lookup_transform(target, source, when,
                                                     timeout=Duration(seconds=0.2))
                return g.from_tf(tf.transform)
            except TransformException:
                continue
        return None

    def on_image(self, msg):
        now = time.monotonic()
        if self.k is None or now - self.last_t < 1.0 / max(self.p('max_rate_hz'), 0.1):
            return
        self.last_t = now
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        res = self.board.pose(gray, self.k, self.dist, int(self.p('min_corners')))
        stamp = Time.from_msg(msg.header.stamp)
        self.optical_frame = msg.header.frame_id
        if res is None:
            with self.lock:
                self.latest = None
            self.publish_debug(img, None, None, msg.header)
            return
        t_cam_board, n, ch, err = res
        with self.lock:
            self.latest = (stamp, msg.header.frame_id, t_cam_board, n, err, now)
        self.publish_debug(img, ch, t_cam_board, msg.header)
        t_rep_cam = self.lookup(self.p('report_frame'), msg.header.frame_id, stamp)
        if t_rep_cam is not None:
            center = t_cam_board.copy()
            center[:3, 3] = (t_cam_board @ np.append(self.board.center3d, 1.0))[:3]
            self.pub_pose.publish(pose_msg(t_rep_cam @ center, self.p('report_frame'),
                                           msg.header.stamp))

    def publish_debug(self, img, ch, t_cam_board, header):
        if self.pub_dbg.get_subscription_count() == 0:
            return
        if ch is not None:
            for u, v in ch.astype(int):
                cv2.circle(img, (int(u), int(v)), 3, (0, 255, 0), -1)
            rvec, _ = cv2.Rodrigues(t_cam_board[:3, :3])
            cv2.drawFrameAxes(img, self.k, self.dist, rvec, t_cam_board[:3, 3],
                              2 * self.board.square)
        else:
            cv2.putText(img, 'sin tablero', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                        (0, 0, 255), 2)
        out = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = header
        self.pub_dbg.publish(out)

    # ------------------------------------------------------------ servicios

    def on_capture(self, req, resp):
        # Una imagen que llegó DESPUÉS de la petición (el brazo ya quieto). Se compara
        # la hora de llegada y no el stamp: el driver puede estampar con el reloj de
        # la cámara.
        t_req = time.monotonic() + 0.1
        deadline = time.monotonic() + 3.0
        got = None
        while time.monotonic() < deadline:
            with self.lock:
                got = self.latest
            if got is not None and got[5] > t_req:
                break
            got = None
            time.sleep(0.05)
        if got is None:
            resp.success, resp.message = False, 'no veo el tablero (o no llegan imágenes)'
            return resp
        stamp, frame, t_cam_board, n, err, _ = got
        if err > float(self.p('max_reproj_px')):
            resp.success = False
            resp.message = f'reproyección {err:.2f} px > {self.p("max_reproj_px")}: ' \
                           '¿imagen movida o square_size mal?'
            return resp
        t_base_hand = self.lookup(self.p('base_frame'), self.p('hand_frame'), stamp)
        if t_base_hand is None:
            resp.success, resp.message = False, 'sin TF base -> mano'
            return resp
        self.samples.append((t_base_hand, t_cam_board, n, err))
        spread = math.degrees(g.rotation_spread([s[0] for s in self.samples]))
        resp.success = True
        resp.message = (f'muestra {len(self.samples)}: {n} esquinas, {err:.2f} px, '
                        f'tablero a {1000 * np.linalg.norm(t_cam_board[:3, 3]):.0f} mm; '
                        f'giro entre muestras hasta {spread:.0f}°')
        self.get_logger().info(resp.message)
        return resp

    def on_clear(self, req, resp):
        self.samples = []
        resp.success, resp.message = True, 'muestras borradas'
        return resp

    def on_solve(self, req, resp):
        if len(self.samples) < 5:
            resp.success = False
            resp.message = f'{len(self.samples)} muestras: hacen falta 5 o más (mejor 12-15)'
            return resp
        a = [s[0] for s in self.samples]
        b = [s[1] for s in self.samples]
        try:
            res = g.solve_hand_eye(a, b)
        except (RuntimeError, ValueError) as e:
            resp.success, resp.message = False, str(e)
            return resp
        hand, mount = self.p('hand_frame'), self.p('mount_frame')
        t_mount_opt = self.lookup(mount, self.optical_frame)
        t_hand_mount_old = self.lookup(hand, mount)
        if t_mount_opt is None or t_hand_mount_old is None:
            resp.success = False
            resp.message = f'sin TF {mount} -> {self.optical_frame} (¿driver y URDF arriba?)'
            return resp
        t_hand_mount = g.mount_from_hand_eye(res['x'], t_mount_opt)
        xyz = t_hand_mount[:3, 3]
        rpy = g.rpy_from_matrix(t_hand_mount[:3, :3])
        dpos = 1000 * np.linalg.norm(xyz - t_hand_mount_old[:3, 3])
        drot = math.degrees(g.rotation_angle(t_hand_mount[:3, :3] @
                                             t_hand_mount_old[:3, :3].T))
        rms = 1000 * math.sqrt(np.mean(np.square(res['pos_err'])))
        worst = int(np.argmax(res['pos_err']))
        out = {
            'camera_mount_xyz': fmt(xyz, 5),
            'camera_mount_rpy': fmt(rpy, 4),
            'method': res['method'],
            'samples': len(self.samples),
            'rotation_spread_deg': round(math.degrees(g.rotation_spread(a)), 1),
            'board_still_rms_mm': round(rms, 2),
            'board_still_max_mm': round(1000 * res['max_pos'], 2),
            'board_still_max_deg': round(math.degrees(max(res['rot_err'])), 2),
            'worst_sample': worst + 1,
            'change_vs_urdf_mm': round(dpos, 1),
            'change_vs_urdf_deg': round(drot, 2),
            'methods': {k: {'rms_mm': round(1000 * v[0], 2), 'max_mm': round(1000 * v[1], 2),
                            'max_deg': round(v[2], 2)} for k, v in res['summary'].items()},
            'raw': [{'base_hand': s[0].round(6).tolist(), 'cam_board': s[1].round(6).tolist(),
                     'corners': int(s[2]), 'reproj_px': round(float(s[3]), 3)}
                    for s in self.samples],
        }
        path = self.p('output_file')
        with open(path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(out, f, sort_keys=False, allow_unicode=True)
        resp.success = True
        resp.message = (
            f'{res["method"]}: el tablero queda quieto a {rms:.1f} mm rms '
            f'(peor {1000 * res["max_pos"]:.1f} mm, muestra {worst + 1}). '
            f'camera_mount_xyz={out["camera_mount_xyz"]} camera_mount_rpy='
            f'{out["camera_mount_rpy"]} (cambia {dpos:.1f} mm y {drot:.1f}° vs la URDF). '
            f'Guardado en {path}')
        self.get_logger().info(resp.message)
        return resp


def main():
    rclpy.init()
    node = HandEye()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
