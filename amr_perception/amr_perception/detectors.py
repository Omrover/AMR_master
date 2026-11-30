"""Detectores de cajas para el nodo `detector`, sin ROS (se prueban solos).

  NcsClient       cliente de ncs_server (la NCS1 en Docker, OpenVINO 2020.3)
  OpenCvDetector  cv2.dnn en el CPU de la NUC, sin el stick: el mismo SSD de Caffe
                  (o el .pb de TF del modelo entrenado, para validarlo antes del IR)

Los dos devuelven [Det(label, score, x0, y0, x1, y1)] en pixeles de la imagen que
reciben. El modelo espera BGR (el IR se convierte con --reverse_input_channels si se
entrenó en RGB), que es lo que da cv_bridge con 'bgr8'.
"""
import collections
import socket
import time

from amr_perception import ncs_server as proto

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

Det = collections.namedtuple('Det', 'label score x0 y0 x1 y1')


def to_pixels(dets, labels, width, height, threshold=0.0):
    """[[clase, score, x0, y0, x1, y1] normalizadas] -> [Det] en pixeles."""
    out = []
    for cls, score, x0, y0, x1, y1 in dets:
        if score < threshold:
            continue
        cls = int(cls)
        label = labels[cls] if 0 <= cls < len(labels) else str(cls)
        out.append(Det(label, float(score), x0 * width, y0 * height,
                       x1 * width, y1 * height))
    return out


def parse_classes(text):
    """'bottle, cup' -> {'bottle', 'cup'}; '' -> None (todas)."""
    names = {c.strip() for c in text.split(',') if c.strip()}
    return names or None


class NcsClient(object):
    """Cliente de ncs_server. detect() reconecta solo en la siguiente llamada si falla."""

    name = 'ncs'

    def __init__(self, host='127.0.0.1', port=5555, timeout=3.0, labels=None):
        self.addr = (host, int(port))
        self.timeout = float(timeout)
        self.sock = None
        self.info = {}
        self.labels_override = labels
        self.labels = list(labels or [])
        self.size = None
        self.last_ms = 0.0

    def connect(self):
        self.close()
        sock = socket.create_connection(self.addr, timeout=self.timeout)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            info = proto.recv_json(sock)
        except Exception:
            sock.close()
            raise
        self.sock = sock
        self.info = info
        self.size = tuple(int(v) for v in info['input'])
        self.labels = list(self.labels_override or info.get('labels') or proto.VOC)
        return info

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None

    def describe(self):
        i = self.info
        return (f'NCS {i.get("model", "?")} en {i.get("device", "?")}, '
                f'entrada {self.size}, {len(self.labels)} clases')

    def detect(self, bgr, threshold):
        if self.sock is None:
            self.connect()
        h, w = bgr.shape[:2]
        small = bgr
        if (w, h) != self.size:
            small = cv2.resize(bgr, self.size, interpolation=cv2.INTER_AREA)
        try:
            proto.send_frame(self.sock, small)
            reply = proto.recv_json(self.sock)
        except (OSError, ValueError):     # incluye socket.timeout y ConnectionError
            self.close()
            raise
        if not reply.get('ok'):
            raise RuntimeError('ncs_server: ' + str(reply.get('error', 'error')))
        self.last_ms = float(reply.get('ms', 0.0))
        return to_pixels(reply['dets'], self.labels, w, h, threshold)


class OpenCvDetector(object):
    """SSD con cv2.dnn en el CPU (Caffe .caffemodel+.prototxt o TF .pb+.pbtxt)."""

    name = 'opencv'

    def __init__(self, model, config='', size=(300, 300), scale=1.0 / 127.5,
                 mean=(127.5, 127.5, 127.5), swap_rb=False, labels=None):
        self.net = cv2.dnn.readNet(model, config) if config else cv2.dnn.readNet(model)
        self.model = model
        self.size = tuple(int(v) for v in size)
        self.scale = float(scale)
        self.mean = tuple(float(v) for v in mean)
        self.swap_rb = bool(swap_rb)
        self.labels = list(labels or proto.VOC)
        self.last_ms = 0.0

    def describe(self):
        return (f'OpenCV CPU {self.model.rsplit("/", 1)[-1]}, entrada {self.size}, '
                f'{len(self.labels)} clases')

    def close(self):
        pass

    def detect(self, bgr, threshold):
        h, w = bgr.shape[:2]
        blob = cv2.dnn.blobFromImage(bgr, self.scale, self.size, self.mean,
                                     swapRB=self.swap_rb, crop=False)
        t0 = time.monotonic()
        self.net.setInput(blob)
        out = self.net.forward()
        self.last_ms = (time.monotonic() - t0) * 1000.0
        return to_pixels(proto.parse_ssd(out, threshold), self.labels, w, h)


def draw(img, dets, color=(0, 255, 0)):
    for d in dets:
        p0, p1 = (int(d.x0), int(d.y0)), (int(d.x1), int(d.y1))
        cv2.rectangle(img, p0, p1, color, 2)
        cv2.putText(img, f'{d.label} {d.score:.2f}', (p0[0], max(14, p0[1] - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
    return img
