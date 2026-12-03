"""Servidor de inferencia de la NCS1 (OpenVINO 2020.3), corre DENTRO del contenedor.

    ros2 run amr_perception ncs_server_docker        # lo arranca en Docker (ver ncs_docker.py)

OpenVINO 2020.3 es la última versión que soporta la NCS1 (Myriad 2) y solo existe para
Python 3.6 / Ubuntu 18.04, así que la inferencia vive en el contenedor
ncs1-openvino:2020.3.2 del laboratorio. ROS 2 Jazzy no entra ahí y DDS entre Eloquent
y Jazzy no es confiable, por eso el nodo `detector` (Jazzy, en la NUC) le manda las
imágenes por un socket TCP local y publica él las detecciones.

Este archivo es compatible con Python 3.6 y solo usa la biblioteca estándar + numpy
(cv2 solo si la imagen no llega del tamaño de la red). El nodo lo importa para usar el
mismo protocolo, así que no hay dos copias que se desincronicen.

Protocolo (un cliente a la vez; una imagen -> una respuesta):
  al conectar, servidor -> cliente: JSON {model, device, input: [w, h], labels}
  cliente -> servidor: cabecera '!4sIII' (b'AMRF', alto, ancho, canales) + BGR uint8
  servidor -> cliente: JSON {ok, ms, dets: [[clase, score, x0, y0, x1, y1], ...]}
      coordenadas normalizadas 0..1; clase = índice en labels (0 = background)
  cada JSON va como '!I' (largo en bytes) + utf-8.

Salida 75 (EX_TEMPFAIL) si la NCS1 no carga la red o falla la primera inferencia: el
lanzador resetea el USB del stick y reintenta una vez, igual que el live.sh del lab.
"""
import argparse
import gc
import json
import os
import signal
import socket
import struct
import sys
import time

import numpy as np

MAGIC = b'AMRF'
FRAME_HDR = struct.Struct('!4sIII')
LEN = struct.Struct('!I')
MAX_JSON = 1 << 20
MAX_FRAME = 1920 * 1080 * 3
EX_TEMPFAIL = 75
MAX_ERRORS = 5          # inferencias fallidas seguidas antes de salir (stick colgado)

VOC = ['background', 'aeroplane', 'bicycle', 'bird', 'boat', 'bottle', 'bus', 'car',
       'cat', 'chair', 'cow', 'diningtable', 'dog', 'horse', 'motorbike', 'person',
       'pottedplant', 'sheep', 'sofa', 'train', 'tvmonitor']


def log(msg):
    # Nunca tumbar el servidor por la codificación de la terminal (3 dic: 'ó' en ASCII).
    try:
        print('[ncs_server] ' + msg, flush=True)
    except UnicodeEncodeError:
        print('[ncs_server] ' + msg.encode('ascii', 'replace').decode('ascii'), flush=True)


# ------------------------------------------------------------------ protocolo

def recv_exact(sock, n):
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        k = sock.recv_into(view[got:], n - got)
        if k == 0:
            raise ConnectionError('conexión cerrada')
        got += k
    return buf


def send_json(sock, obj):
    data = json.dumps(obj).encode('utf-8')
    sock.sendall(LEN.pack(len(data)) + data)


def recv_json(sock):
    (n,) = LEN.unpack(bytes(recv_exact(sock, LEN.size)))
    if n > MAX_JSON:
        raise ValueError('JSON de %d bytes' % n)
    return json.loads(bytes(recv_exact(sock, n)).decode('utf-8'))


def send_frame(sock, img):
    img = np.ascontiguousarray(img, dtype=np.uint8)
    if img.ndim == 2:
        img = img[:, :, np.newaxis]
    h, w, c = img.shape
    sock.sendall(FRAME_HDR.pack(MAGIC, h, w, c) + img.tobytes())


def recv_frame(sock):
    magic, h, w, c = FRAME_HDR.unpack(bytes(recv_exact(sock, FRAME_HDR.size)))
    if magic != MAGIC:
        raise ValueError('cabecera inválida %r' % magic)
    n = h * w * c
    if c not in (1, 3) or n == 0 or n > MAX_FRAME:
        raise ValueError('imagen de %dx%dx%d' % (w, h, c))
    return np.frombuffer(recv_exact(sock, n), dtype=np.uint8).reshape(h, w, c)


def parse_ssd(out, threshold):
    """Salida DetectionOutput [1, 1, N, 7] de un SSD -> [[clase, score, x0, y0, x1, y1]].

    Cada fila es [image_id, clase, score, x0, y0, x1, y1]; image_id < 0 marca el fin.
    Mismo formato para el SSD de Caffe (mobilenet-ssd) y el de TF Object Detection API
    convertido con el Model Optimizer, y para cv2.dnn.
    """
    dets = []
    for row in np.asarray(out, dtype=np.float32).reshape(-1, 7):
        if row[0] < 0:
            break
        score = float(row[2])
        if score < threshold:
            continue
        x0, y0, x1, y1 = (min(max(float(v), 0.0), 1.0) for v in row[3:7])
        if x1 <= x0 or y1 <= y0:
            continue
        dets.append([int(row[1]), score, x0, y0, x1, y1])
    return dets


def read_labels(path):
    with open(path, encoding='utf-8') as f:
        return [line.strip() for line in f if line.strip()]


def load_labels(path, model):
    """--labels, si no <modelo>.labels junto al .xml, si no las 21 clases de VOC.

    Línea i = nombre de la clase i; la línea 0 es 'background'.
    """
    if path:
        return read_labels(path)
    side = os.path.splitext(model)[0] + '.labels'
    if os.path.isfile(side):
        return read_labels(side)
    return list(VOC)


# ------------------------------------------------------------------ inferencia

class OpenVinoBackend(object):
    """Red IR (FP16) cargada en MYRIAD (la NCS1) o CPU con la API IECore de 2020.3."""

    def __init__(self, model, device):
        from openvino.inference_engine import IECore
        self.device = device
        self.ie = IECore()   # vive mientras exista la red cargada
        self.net = self.ie.read_network(model=model,
                                        weights=os.path.splitext(model)[0] + '.bin')
        # Solo net.inputs / net.outputs: en 2020.3, tocar net.layers o query_network
        # sobre la red que se va a cargar la pasa a formato legacy y MYRIAD la rechaza
        # ("Unexpected CNNNetwork format"). Lo mismo hace el inference_node del lab.
        self.input = next(iter(self.net.inputs))
        self.output = next(iter(self.net.outputs))
        for name, data in self.net.outputs.items():
            if list(data.shape)[-1:] == [7]:
                self.output = name
        _, _, self.h, self.w = self.net.inputs[self.input].shape
        self.exec_net = self.ie.load_network(network=self.net, device_name=device,
                                             num_requests=1)

    def infer(self, bgr):
        if bgr.shape[0] != self.h or bgr.shape[1] != self.w:
            import cv2
            bgr = cv2.resize(bgr, (self.w, self.h))
        if bgr.shape[2] == 1:
            bgr = np.repeat(bgr, 3, axis=2)
        blob = np.ascontiguousarray(bgr.transpose(2, 0, 1)[np.newaxis], dtype=np.float32)
        return self.exec_net.infer({self.input: blob})[self.output]

    def close(self):
        # Primero la red cargada y luego el plugin: así ncDeviceClose deja el stick
        # listo para la siguiente corrida (mismo orden que el lab).
        self.exec_net = None
        self.net = None
        gc.collect()
        self.ie = None
        gc.collect()


def listen(host, port):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    return srv


def serve(backend, srv, hello, threshold, max_clients=None):
    """Atiende clientes uno por uno. Devuelve EX_TEMPFAIL si el stick deja de responder."""
    clients = 0
    while max_clients is None or clients < max_clients:
        conn, addr = srv.accept()
        clients += 1
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        log('cliente %s:%d conectado' % addr[:2])
        errors = 0
        n, ms_sum, t_log = 0, 0.0, time.monotonic()
        try:
            send_json(conn, hello)
            while True:
                img = recv_frame(conn)
                t0 = time.monotonic()
                try:
                    out = backend.infer(img)
                except Exception as e:   # RuntimeError del plugin (stick desconectado...)
                    errors += 1
                    send_json(conn, {'ok': False, 'error': str(e)})
                    log('inferencia falló (%d/%d): %s' % (errors, MAX_ERRORS, e))
                    if errors >= MAX_ERRORS:
                        return EX_TEMPFAIL
                    continue
                errors = 0
                ms = (time.monotonic() - t0) * 1000.0
                send_json(conn, {'ok': True, 'ms': round(ms, 1),
                                 'dets': parse_ssd(out, threshold)})
                n += 1
                ms_sum += ms
                if time.monotonic() - t_log >= 10.0:
                    dt = time.monotonic() - t_log
                    log('%.1f fps, %.0f ms por inferencia' % (n / dt, ms_sum / max(n, 1)))
                    n, ms_sum, t_log = 0, 0.0, time.monotonic()
        except (ConnectionError, ValueError, OSError) as e:
            log('cliente desconectado: %s' % e)
        finally:
            conn.close()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description='Servidor de inferencia SSD para la NCS1.')
    ap.add_argument('--model', required=True, help='.xml del IR (el .bin al lado)')
    ap.add_argument('--device', default='MYRIAD', help='MYRIAD (NCS1) o CPU')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--labels', default='', help='por defecto <modelo>.labels o VOC')
    ap.add_argument('--threshold', type=float, default=0.2,
                    help='score mínimo que se manda (el nodo filtra con el suyo)')
    args = ap.parse_args(argv)

    # Como PID 1 de un contenedor, SIGTERM se ignora si no tiene handler: sin esto
    # `docker stop` mataría el proceso a los 10 s sin liberar el stick.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    labels = load_labels(args.labels, args.model)
    t0 = time.monotonic()
    try:
        backend = OpenVinoBackend(args.model, args.device)
        backend.infer(np.zeros((backend.h, backend.w, 3), np.uint8))   # calienta y prueba
    except Exception as e:
        log('no cargó %s en %s: %s' % (args.model, args.device, e))
        return EX_TEMPFAIL if args.device.startswith('MYRIAD') else 1
    log('%s en %s, entrada %dx%d, %d clases, listo en %.1f s' % (
        os.path.basename(args.model), args.device, backend.w, backend.h, len(labels),
        time.monotonic() - t0))
    hello = {'model': os.path.basename(args.model), 'device': args.device,
             'input': [int(backend.w), int(backend.h)], 'labels': labels}
    code = 0
    srv = None
    try:
        srv = listen(args.host, args.port)
        log('escuchando en %s:%d' % (args.host, args.port))
        code = serve(backend, srv, hello, args.threshold)
    except KeyboardInterrupt:
        pass
    except OSError as e:
        log('no pude abrir %s:%d: %s (¿otro ncs_server corriendo?)' % (
            args.host, args.port, e))
        code = 1
    finally:
        if srv is not None:
            srv.close()
        backend.close()
        log('stick liberado')
    return code


if __name__ == '__main__':
    sys.exit(main())
