"""detector: imagen de color -> vision_msgs/Detection2DArray (cajas + clase + score).

    ros2 launch amr_perception perception.launch.py source:=detections              # NCS1
    ros2 launch amr_perception perception.launch.py source:=detections backend:=opencv

Backends (parámetro backend):
  ncs     manda la imagen a ncs_server (la NCS1 en Docker; arrancarlo antes con
          `ros2 run amr_perception ncs_server_docker`). Si no está, reintenta solo.
  opencv  el mismo tipo de SSD con cv2.dnn en el CPU de la NUC. Sirve para probar todo
          sin el stick y para validar el modelo entrenado (.pb) antes de convertirlo.

Cada Detection2DArray lleva el header (stamp y frame) de SU imagen: object_localizer
busca con ese stamp la profundidad y la TF del brazo, así que no importa que la
inferencia tarde ~100 ms. Se publica aunque no haya detecciones (la tasa de
/detections es la tasa de inferencia). class_id = nombre de la clase ('bottle').

Trabaja siempre con la imagen más nueva: un hilo aparte toma la última que llegó y
descarta las que se acumularon mientras inferenciaba.
"""
import os
import threading
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from amr_perception import detectors as dt
from amr_perception import ncs_server as proto


class Detector(Node):

    def __init__(self):
        super().__init__('detector')
        d = self.declare_parameter
        d('backend', 'ncs')
        d('image_topic', '/camera/color/image_raw')
        d('detections_topic', 'detections')
        d('conf_threshold', 0.5)
        d('classes', '')                 # 'bottle,cup'; '' = todas
        d('max_rate_hz', 15.0)
        d('labels_file', '')             # '' = las del servidor / <modelo>.labels / VOC
        d('ncs_host', '127.0.0.1')
        d('ncs_port', 5555)
        d('ncs_timeout', 3.0)
        d('opencv_model', '~/amr_models/mobilenet-ssd.caffemodel')
        d('opencv_config', '~/amr_models/mobilenet-ssd.prototxt')
        d('opencv_input', [300, 300])
        d('opencv_scale', 1.0 / 127.5)
        d('opencv_mean', [127.5, 127.5, 127.5])
        d('opencv_swap_rb', False)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p
        self.bridge = CvBridge()
        self.classes = dt.parse_classes(p('classes'))
        self.backend = None
        self.cond = threading.Condition()
        self.latest = None
        self.running = True
        self.stats = {'n': 0, 'ms': 0.0, 'dropped': 0, 'dets': {}, 't': time.monotonic()}
        self.last_warn = 0.0

        self.pub = self.create_publisher(Detection2DArray, p('detections_topic'), 10)
        self.pub_dbg = self.create_publisher(Image, '~/debug_image', 1)
        latest_only = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Image, p('image_topic'), self.on_image, latest_only)
        self.worker = threading.Thread(target=self.loop, daemon=True)
        self.worker.start()
        self.get_logger().info(
            f'backend {p("backend")}, {p("image_topic")} -> {self.pub.topic_name}, '
            f'umbral {p("conf_threshold")}, clases {sorted(self.classes or []) or "todas"}')

    # ------------------------------------------------------------ backend

    def make_backend(self):
        p = self.p
        labels = proto.read_labels(os.path.expanduser(p('labels_file'))) \
            if p('labels_file') else None
        if p('backend') == 'ncs':
            b = dt.NcsClient(p('ncs_host'), p('ncs_port'), p('ncs_timeout'), labels)
            b.connect()
            return b
        if p('backend') == 'opencv':
            model = os.path.expanduser(p('opencv_model'))
            config = os.path.expanduser(p('opencv_config'))
            if labels is None:
                labels = proto.load_labels('', model)
            return dt.OpenCvDetector(model, config, p('opencv_input'), p('opencv_scale'),
                                     p('opencv_mean'), p('opencv_swap_rb'), labels)
        raise ValueError(f'backend desconocido: {p("backend")} (ncs | opencv)')

    def warn(self, msg, every=5.0):
        if time.monotonic() - self.last_warn >= every:
            self.last_warn = time.monotonic()
            self.get_logger().warning(msg)

    # ------------------------------------------------------------ imágenes

    def on_image(self, msg):
        with self.cond:
            if self.latest is not None:
                self.stats['dropped'] += 1
            self.latest = msg
            self.cond.notify()

    def loop(self):
        period = 1.0 / max(float(self.p('max_rate_hz')), 0.1)
        last = 0.0
        while self.running:
            wait = period - (time.monotonic() - last)
            if wait > 0.0:
                time.sleep(wait)        # antes de tomar la imagen: así es la más nueva
            with self.cond:
                if self.latest is None:
                    self.cond.wait(timeout=0.5)
                msg, self.latest = self.latest, None
            if msg is None:
                continue
            last = time.monotonic()
            try:
                if self.backend is None:
                    self.backend = self.make_backend()
                    self.get_logger().info('listo: ' + self.backend.describe())
                self.process(msg)
            except (OSError, ValueError, RuntimeError, KeyError) as e:
                if self.backend is not None:
                    self.backend.close()
                    self.backend = None
                hint = ''
                if self.p('backend') == 'ncs':
                    hint = (' ¿Está corriendo `ros2 run amr_perception ncs_server_docker`'
                            f' en el puerto {self.p("ncs_port")}?')
                self.warn(f'sin detector ({type(e).__name__}: {e}).{hint}')
                time.sleep(1.0)
            except Exception as e:  # noqa: BLE001 - p. ej. cv2.error con un modelo roto
                self.warn(f'error en la inferencia: {type(e).__name__}: {e}')
                time.sleep(1.0)

    def process(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        dets = self.backend.detect(img, float(self.p('conf_threshold')))
        if self.classes is not None:
            dets = [x for x in dets if x.label in self.classes]
        out = Detection2DArray()
        out.header = msg.header
        for x in dets:
            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = (x.x0 + x.x1) / 2.0
            det.bbox.center.position.y = (x.y0 + x.y1) / 2.0
            det.bbox.size_x = x.x1 - x.x0
            det.bbox.size_y = x.y1 - x.y0
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = x.label
            hyp.hypothesis.score = x.score
            det.results.append(hyp)
            out.detections.append(det)
        self.pub.publish(out)
        self.account(dets)
        if self.pub_dbg.get_subscription_count() > 0:
            dt.draw(img, dets)
            cv2.putText(img, f'{self.backend.name} {self.backend.last_ms:.0f} ms', (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2, cv2.LINE_AA)
            dbg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            dbg.header = msg.header
            self.pub_dbg.publish(dbg)

    def account(self, dets):
        s = self.stats
        s['n'] += 1
        s['ms'] += self.backend.last_ms
        for x in dets:
            s['dets'][x.label] = max(s['dets'].get(x.label, 0.0), x.score)
        dt_s = time.monotonic() - s['t']
        if dt_s >= 10.0:
            seen = ', '.join(f'{k} {v:.2f}' for k, v in sorted(s['dets'].items())) or 'nada'
            self.get_logger().info(
                f'{s["n"] / dt_s:.1f} fps, {s["ms"] / max(s["n"], 1):.0f} ms por inferencia, '
                f'{s["dropped"]} imágenes saltadas; vio: {seen}')
            self.stats = {'n': 0, 'ms': 0.0, 'dropped': 0, 'dets': {}, 't': time.monotonic()}

    def destroy_node(self):
        self.running = False
        with self.cond:
            self.cond.notify()
        self.worker.join(timeout=2.0)
        if self.backend is not None:
            self.backend.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
