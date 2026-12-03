"""object_localizer: caja 2D + profundidad alineada + K -> punto 3D -> output_frame.

Servicio detect_object (amr_interfaces/DetectObject): espera hasta timeout_s una imagen
NUEVA con la clase pedida y devuelve la pose (posición; orientación identidad, el
agarre es horizontal) en output_frame, lista para PickObject FROM_POSE.

Fuentes de cajas (parámetro source):
  tag         AprilTag 36h11 pegado en la pieza (prueba hoy, sin modelo entrenado).
              target_class: "" o "tag" = cualquiera, "tag:3" = id 3.
  detections  vision_msgs/Detection2DArray en `detections_topic` (nodo detector: la
              NCS1 o OpenCV), con el stamp de la imagen en que se detectó. Se procesa
              al llegar cada detección, con la profundidad y la TF de ESE instante.
              target_class = nombre de la clase ('bottle'); '' = cualquiera.

La profundidad es la mediana dentro de la mitad central de la caja (sin huecos ni
fondo); el punto sale en la superficie que ve la cámara. Para llevarlo al punto de
agarre:
  ray_offset     m que se mete en la pieza, en horizontal y en la dirección en que la
                 mira la cámara (medio fondo de la pieza: 0.02 para una de 4 cm).
  center_offset  [x, y, z] fijo en output_frame, p. ej. [0, 0, -0.01].

Filtro por tamaño (solo con detections): con la profundidad, cada caja se pasa a metros
(ancho y alto vistos). Las que no caen en [size_min, size_max] se descartan: una caja de
cartón, una pierna o un pedazo de piso no miden lo que la pieza. 0 = sin límite. En la
imagen de debug las aceptadas muestran su tamaño en cm y las descartadas salen en rojo.

Respaldo por plano (plane_fallback, solo con detections): una pieza o una mesa brillante
reflejan el patrón infrarrojo y la caja queda sin profundidad. Entonces el pie de la caja
(donde la pieza toca la mesa) se proyecta sobre el plano z = table_z del output_frame:
eso da x, y; z = table_z + object_height / 2. table_z = 0 la estima de la profundidad
válida de la mitad de abajo de la imagen (las orillas de la mesa), en el mismo frame, así
que un error de altura de la cámara se cancela. Sin object_height no hay respaldo. En la
imagen de debug salen en amarillo ([plano]); sin profundidad ni respaldo, en naranja.
Con continuous:=true publica ~/object_pose a max_rate_hz para la prueba con cinta. Mientras
alguien mira ~/debug_image también procesa (sin publicar la pose).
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

Found = collections.namedtuple('Found',
                               'cls score box uv z xyz_out frame stamp arrival wh src')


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
        d('ray_offset', 0.0)
        d('size_min', [0.0, 0.0])        # m (ancho, alto) vistos; 0 = sin límite
        # ROI en el marco de salida (3 dic: un "cilindro fantasma" fuera de las líneas de la
        # mesa): detect_object solo acepta piezas con x, y dentro. [0, 0] = sin límite.
        d('roi_x', [0.0, 0.0])
        d('roi_y', [0.0, 0.0])
        d('size_max', [0.0, 0.0])
        d('plane_fallback', False)       # sin profundidad: pie de la caja ∩ plano de la mesa
        d('table_z', 0.0)                # m en output_frame; 0 = estimarla de la profundidad
        d('object_height', 0.0)          # m, alto real de la pieza; 0 = sin respaldo
        d('continuous', False)
        d('max_rate_hz', 5.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        self.bridge = CvBridge()
        self.k = self.dist = None
        self.depths = collections.deque(maxlen=15)     # (stamp_ns, arrival, imagen)
        self.images = collections.deque(maxlen=15)     # (stamp_ns, Image), modo detections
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
                                     self.on_detections, 10, callback_group=cam)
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

    def tag_boxes(self, img):
        """[(clase, score, (u0, v0, u1, v1), z_respaldo)] de los AprilTag de la imagen."""
        out = []
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        for tid, c in markers.detect(gray, self.p('tag_family')):
            z_pnp = markers.tag_center_depth(c, float(self.p('tag_size')), self.k, self.dist)
            box = (c[:, 0].min(), c[:, 1].min(), c[:, 0].max(), c[:, 1].max())
            out.append((f'tag:{tid}', 1.0, box, z_pnp))
        return out

    @staticmethod
    def detection_boxes(arr):
        """Detection2DArray -> [(clase, score, (u0, v0, u1, v1), None)] en pixeles."""
        out = []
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

    def wanted(self, now):
        """¿Hay que procesar ahora? (continuo, un detect_object esperando o alguien mirando
        ~/debug_image; y la tasa)."""
        if self.k is None:
            return False
        if (not self.p('continuous') and self.pending == 0
                and self.pub_dbg.get_subscription_count() == 0):
            return False
        if now - self.last_t < 1.0 / max(self.p('max_rate_hz'), 0.1):
            return False
        self.last_t = now
        return True

    def on_image(self, msg):
        if self.p('source') == 'detections':
            with self.lock:
                self.images.append((Time.from_msg(msg.header.stamp).nanoseconds, msg))
            return
        now = time.monotonic()
        if not self.wanted(now):
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.process(msg.header, img, img.shape[:2], self.tag_boxes(img), now)

    def on_detections(self, arr):
        now = time.monotonic()
        if not self.wanted(now):
            return
        stamp = Time.from_msg(arr.header.stamp).nanoseconds
        with self.lock:
            same = [m for s, m in self.images if abs(s - stamp) < 1e6]
        img = self.bridge.imgmsg_to_cv2(same[-1], desired_encoding='bgr8') if same else None
        header = arr.header
        if same and not header.frame_id:
            header = same[-1].header
        self.process(header, img, img.shape[:2] if img is not None else None,
                     self.detection_boxes(arr), now)

    def process(self, header, img, size, boxes, now):
        """Cajas en pixeles de color -> puntos en output_frame (profundidad + K + TF)."""
        stamp = Time.from_msg(header.stamp)
        depth = self.depth_for(stamp.nanoseconds)
        t_out_cam = self.lookup(self.p('output_frame'), header.frame_id, stamp)
        if t_out_cam is None:
            self.get_logger().warning(
                f'sin TF {self.p("output_frame")} -> {header.frame_id}',
                throttle_duration_sec=5.0)
        found, rejected, blind = [], [], []
        off = np.asarray(self.p('center_offset'), dtype=np.float64)
        ray_off = float(self.p('ray_offset'))
        filt = self.p('source') == 'detections'
        smin = [float(v) for v in self.p('size_min')]
        smax = [float(v) for v in self.p('size_max')]
        obj_h = float(self.p('object_height'))
        use_plane = filt and bool(self.p('plane_fallback')) and obj_h > 0.0
        table = None
        for cls, score, box, z_pnp in boxes:
            z = None
            if depth is not None:
                sy, sx = (1.0, 1.0)
                if size is not None:
                    sy, sx = depth.shape[0] / size[0], depth.shape[1] / size[1]
                z = g.depth_in_box(depth, (box[0] * sx, box[1] * sy, box[2] * sx, box[3] * sy),
                                   scale=float(self.p('depth_scale')),
                                   shrink=float(self.p('box_shrink')))
            if z is None:
                z = z_pnp
            if t_out_cam is None:
                continue
            src = 'prof'
            uv = ((box[0] + box[2]) / 2.0, (box[1] + box[3]) / 2.0)
            if z is not None:
                p_cam = g.deproject(uv[0], uv[1], z, self.k)
                xyz = (t_out_cam @ np.append(p_cam, 1.0))[:3]
            else:
                if use_plane and table is None:
                    table = self.table_height(depth, size, boxes, t_out_cam)
                hit = (g.ray_plane_z(t_out_cam, uv[0], box[3], self.k, table)
                       if use_plane and table is not None else None)
                if hit is None:
                    blind.append((cls, box))
                    continue
                xyz, z = hit
                xyz = xyz.copy()
                xyz[2] = table + obj_h / 2.0
                src = 'plano'
            wh = g.box_size_m(box, z, self.k)
            if filt and not g.size_ok(wh, smin, smax):
                rejected.append((cls, box, wh))
                continue
            xyz = xyz + ray_off * g.horizontal_dir(t_out_cam[:3, 3], xyz) + off
            found.append(Found(cls, score, box, uv, z, xyz, self.p('output_frame'),
                               header.stamp, now, wh, src))
        with self.lock:
            self.results = found
            self.result_arrival = now
        if found and self.p('continuous'):
            self.pub_pose.publish(self.pose(max(found, key=lambda f: f.score)))
        if img is not None:
            self.publish_debug(img, found, depth is None, header, rejected, blind, table)

    def table_height(self, depth, size, boxes, t_out_cam):
        """table_z fijo, o estimado de la profundidad válida (None si no se puede)."""
        fixed = float(self.p('table_z'))
        if fixed > 0.0:
            return fixed
        if depth is None:
            return None
        sy, sx = (1.0, 1.0)
        if size is not None:
            sy, sx = depth.shape[0] / size[0], depth.shape[1] / size[1]
        k = self.k.copy()
        k[0, :] *= sx
        k[1, :] *= sy
        return g.plane_height(depth, k, t_out_cam, scale=float(self.p('depth_scale')),
                              exclude=[(b[0] * sx, b[1] * sy, b[2] * sx, b[3] * sy)
                                       for _, _, b, _ in boxes])

    def in_roi(self, f):
        rx = [float(v) for v in self.p('roi_x')]
        ry = [float(v) for v in self.p('roi_y')]
        x, y = float(f.xyz_out[0]), float(f.xyz_out[1])
        if len(rx) == 2 and rx[0] < rx[1] and not rx[0] <= x <= rx[1]:
            return False
        if len(ry) == 2 and ry[0] < ry[1] and not ry[0] <= y <= ry[1]:
            return False
        return True

    def pose(self, f):
        m = PoseStamped()
        m.header.frame_id = f.frame
        m.header.stamp = f.stamp
        m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in f.xyz_out)
        m.pose.orientation.w = 1.0
        return m

    def publish_debug(self, img, found, no_depth, header, rejected=(), blind=(), table=None):
        if self.pub_dbg.get_subscription_count() == 0:
            return
        for f in found:
            u0, v0, u1, v1 = (int(v) for v in f.box)
            col = (0, 255, 0) if f.src == 'prof' else (0, 255, 255)
            cv2.rectangle(img, (u0, v0), (u1, v1), col, 2)
            x, y, z = f.xyz_out
            w, h = f.wh
            tag = '' if f.src == 'prof' else ' [plano]'
            cv2.putText(img, f'{f.cls} {x:.3f} {y:.3f} {z:.3f} '
                             f'({w * 100:.0f}x{h * 100:.0f}cm){tag}',
                        (u0, max(15, v0 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        for cls, box in blind:
            u0, v0, u1, v1 = (int(v) for v in box)
            cv2.rectangle(img, (u0, v0), (u1, v1), (0, 140, 255), 1)
            cv2.putText(img, f'{cls}: sin prof.', (u0, max(15, v0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 140, 255), 1)
        if table is not None:
            cv2.putText(img, f'mesa z={table:.3f}', (10, img.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        for cls, box, (w, h) in rejected:
            u0, v0, u1, v1 = (int(v) for v in box)
            cv2.rectangle(img, (u0, v0), (u1, v1), (0, 0, 255), 1)
            cv2.putText(img, f'{cls}? {w * 100:.0f}x{h * 100:.0f}cm', (u0, max(15, v0 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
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
                          and f.score >= req.min_confidence and self.in_roi(f)]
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
                        f'a {best.z:.3f} m de la cámara'
                        + (' (sin profundidad: plano de la mesa)' if best.src == 'plano'
                           else ''))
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
