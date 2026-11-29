"""object_localizer: caja 2D + profundidad alineada + K -> punto 3D -> output_frame.

Servicio detect_object (amr_interfaces/DetectObject): espera hasta timeout_s una imagen
NUEVA con la clase pedida y devuelve la pose (posición; orientación identidad, el
agarre es horizontal) en output_frame, lista para PickObject FROM_POSE.

Fuentes de cajas (parámetro source):
  tag         AprilTag 36h11 pegado en la pieza (prueba hoy, sin modelo entrenado).
              target_class: "" o "tag" = cualquiera, "tag:3" = id 3.
  detections  vision_msgs/Detection2DArray en `detections_topic` (la NCS1), con el
              stamp de la imagen en que se detectó. target_class = class_id.

La profundidad es la mediana dentro de la mitad central de la caja (sin huecos ni
fondo); el punto sale en la superficie que ve la cámara. center_offset (m, en
output_frame) lo lleva al punto de agarre, p. ej. [0, 0, -0.02] para bajar a la mitad
de una pieza de 4 cm vista desde arriba. Con continuous:=true publica ~/object_pose
a max_rate_hz para la prueba de precisión con cinta.
"""
import collections
import threading
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3D, ObjectHypothesisWithPose

from amr_interfaces.srv import DetectObject
from amr_perception import geometry as g
from amr_perception import markers

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

Found = collections.namedtuple('Found', 'cls score box uv z xyz_out frame stamp arrival')


class ObjectLocalizer(Node):

    def __init__(self):
        super().__init__('object_localizer')
        d = self.declare_parameter
        d('source', 'tag')
        d('image_topic', '/camera/color/image_raw')
        d('depth_topic', '/camera/depth/image_raw')     # alineada a color (D2C)
        d('camera_info_topic', '/camera/color/camera_info')
        d('detections_topic', 'detections')
        d('output_frame', 'base_footprint')
        d('depth_scale', 0.001)          # 16UC1 en mm
        d('box_shrink', 0.5)
        d('max_depth_dt', 0.1)           # s entre la imagen de color y la de profundidad
        d('tag_family', '36h11')
        d('tag_size', 0.04)              # m, solo para el respaldo PnP
        d('center_offset', [0.0, 0.0, 0.0])
        d('continuous', False)
        d('max_rate_hz', 5.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        self.bridge = CvBridge()
        self.k = self.dist = None
        self.depths = collections.deque(maxlen=15)     # (stamp_ns, arrival, imagen)
        self.dets = collections.deque(maxlen=15)       # Detection2DArray
        self.lock = threading.Lock()
        self.results = []                              # Found de la última imagen
        self.result_arrival = 0.0
        self.pending = 0
        self.last_t = 0.0

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.pub_pose = self.create_publisher(PoseStamped, '~/object_pose', 10)
        self.pub_dbg = self.create_publisher(Image, '~/debug_image', 1)
        latest_only = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST)
        cam = MutuallyExclusiveCallbackGroup()
        self.create_subscription(CameraInfo, p('camera_info_topic'), self.on_info,
                                 qos_profile_sensor_data, callback_group=cam)
        self.create_subscription(Image, p('depth_topic'), self.on_depth,
                                 qos_profile_sensor_data, callback_group=cam)
        self.create_subscription(Image, p('image_topic'), self.on_image, latest_only,
                                 callback_group=cam)
        if p('source') == 'detections':
            self.create_subscription(Detection2DArray, p('detections_topic'),
                                     self.dets.append, 10, callback_group=cam)
        self.create_service(DetectObject, 'detect_object', self.on_detect,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f'fuente {p("source")} -> {p("output_frame")}')

    # ------------------------------------------------------------ entradas

    def on_info(self, msg):
        self.k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist = np.array(msg.d if len(msg.d) else [0.0] * 5, dtype=np.float64)

    def on_depth(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        with self.lock:
            self.depths.append((stamp, time.monotonic(), img))

    def depth_for(self, stamp_ns):
        """La profundidad más cercana en tiempo a la imagen de color."""
        with self.lock:
            if not self.depths:
                return None
            best = min(self.depths, key=lambda e: abs(e[0] - stamp_ns))
        if abs(best[0] - stamp_ns) > self.p('max_depth_dt') * 1e9:
            return None
        return best[2]

    def lookup(self, target, source, stamp):
        for when in (stamp, Time()):
            try:
                tf = self.tf_buffer.lookup_transform(target, source, when,
                                                     timeout=Duration(seconds=0.2))
                return g.from_tf(tf.transform)
            except TransformException:
                continue
        return None

    # ------------------------------------------------------------ cajas

    def boxes(self, img, stamp_ns):
        """[(clase, score, (u0, v0, u1, v1), z_respaldo o None)] en pixeles de color."""
        out = []
        if self.p('source') == 'tag':
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            for tid, c in markers.detect(gray, self.p('tag_family')):
                z_pnp = markers.tag_center_depth(c, float(self.p('tag_size')), self.k, self.dist)
                box = (c[:, 0].min(), c[:, 1].min(), c[:, 0].max(), c[:, 1].max())
                out.append((f'tag:{tid}', 1.0, box, z_pnp))
            return out
        with self.lock:
            arrays = list(self.dets)
        if not arrays:
            return out
        arr = min(arrays, key=lambda a: abs(Time.from_msg(a.header.stamp).nanoseconds - stamp_ns))
        if abs(Time.from_msg(arr.header.stamp).nanoseconds - stamp_ns) > 0.15e9:
            return out
        for det in arr.detections:
            if not det.results:
                continue
            hyp = max(det.results, key=lambda r: r.hypothesis.score).hypothesis
            cx, cy = det.bbox.center.position.x, det.bbox.center.position.y
            w, h = det.bbox.size_x, det.bbox.size_y
            out.append((hyp.class_id, float(hyp.score),
                        (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2), None))
        return out

    @staticmethod
    def matches(cls, target):
        if target in ('', 'tag', '*'):
            return True
        return cls == target

    # ------------------------------------------------------------ proceso

    def on_image(self, msg):
        now = time.monotonic()
        if self.k is None or (not self.p('continuous') and self.pending == 0):
            return
        if now - self.last_t < 1.0 / max(self.p('max_rate_hz'), 0.1):
            return
        self.last_t = now
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        stamp = Time.from_msg(msg.header.stamp)
        depth = self.depth_for(stamp.nanoseconds)
        t_out_cam = self.lookup(self.p('output_frame'), msg.header.frame_id, stamp)
        found = []
        off = np.asarray(self.p('center_offset'), dtype=np.float64)
        for cls, score, box, z_pnp in self.boxes(img, stamp.nanoseconds):
            z = None
            if depth is not None:
                sy, sx = depth.shape[0] / img.shape[0], depth.shape[1] / img.shape[1]
                z = g.depth_in_box(depth, (box[0] * sx, box[1] * sy, box[2] * sx, box[3] * sy),
                                   scale=float(self.p('depth_scale')),
                                   shrink=float(self.p('box_shrink')))
            if z is None:
                z = z_pnp
            if z is None or t_out_cam is None:
                continue
            uv = ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)
            p_cam = g.deproject(uv[0], uv[1], z, self.k)
            xyz = (t_out_cam @ np.append(p_cam, 1.0))[:3] + off
            found.append(Found(cls, score, box, uv, z, xyz, self.p('output_frame'),
                               msg.header.stamp, now))
        with self.lock:
            self.results = found
            self.result_arrival = now
        if found and self.p('continuous'):
            self.pub_pose.publish(self.pose(max(found, key=lambda f: f.score)))
        self.publish_debug(img, found, depth is None, msg.header)

    def pose(self, f):
        m = PoseStamped()
        m.header.frame_id = f.frame
        m.header.stamp = f.stamp
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in f.xyz_out)
        m.pose.orientation.w = 1.0
        return m

    def publish_debug(self, img, found, no_depth, header):
        if self.pub_dbg.get_subscription_count() == 0:
            return
        for f in found:
            u0, v0, u1, v1 = (int(v) for v in f.box)
            cv2.rectangle(img, (u0, v0), (u1, v1), (0, 255, 0), 2)
            x, y, z = f.xyz_out
            cv2.putText(img, f'{f.cls} {x:.3f} {y:.3f} {z:.3f}', (u0, max(15, v0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        if no_depth:
            cv2.putText(img, 'sin profundidad', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 0, 255), 2)
        out = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = header
        self.pub_dbg.publish(out)

    # ------------------------------------------------------------ servicio

    def on_detect(self, req, resp):
        timeout = req.timeout_s if req.timeout_s > 0.0 else 3.0
        t_req = time.monotonic()
        self.pending += 1
        best = None
        try:
            while time.monotonic() - t_req < timeout:
                with self.lock:
                    arrival, found = self.result_arrival, list(self.results)
                if arrival > t_req:
                    ok = [f for f in found if self.matches(f.cls, req.target_class)
                          and f.score >= req.min_confidence]
                    if ok:
                        best = max(ok, key=lambda f: f.score)
                        break
                time.sleep(0.05)
        finally:
            self.pending -= 1
        if best is None:
            resp.success = False
            resp.message = (f'no vi "{req.target_class or "cualquiera"}" en {timeout:.1f} s'
                            if self.k is not None else 'sin camera_info')
            return resp
        resp.success = True
        resp.pose = self.pose(best)
        resp.confidence = float(best.score)
        det = Detection3D()
        det.header = resp.pose.header
        det.bbox.center = resp.pose.pose
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = best.cls
        hyp.hypothesis.score = float(best.score)
        hyp.pose.pose = resp.pose.pose
        det.results.append(hyp)
        resp.detection = det
        x, y, z = best.xyz_out
        resp.message = (f'{best.cls} en ({x:.3f}, {y:.3f}, {z:.3f}) {best.frame}, '
                        f'a {best.z:.3f} m de la cámara')
        self.get_logger().info(resp.message)
        return resp


def main():
    rclpy.init()
    node = ObjectLocalizer()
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
