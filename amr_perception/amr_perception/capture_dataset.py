"""Guarda imágenes de la cámara del brazo para el dataset del detector.

    ros2 run amr_perception capture_dataset --key --out ~/amr_train/dataset/images --prefix cil
    ros2 run amr_perception capture_dataset --out ~/amr_train/dataset/images --count 150

Dos modos:
  --key   una foto por tecla: espacio (o cualquier tecla) = foto, q = terminar. Guarda el
          primer cuadro que llega DESPUÉS de la tecla, así no sale movido si acabas de
          acomodar la pieza. Sin terminal interactiva (entrada redirigida), cada Enter es
          una foto.
  (auto)  una foto cada --every segundos, solo si la imagen cambió (diferencia media de
          grises > --min-change sobre una versión chica): puedes ir moviendo la pieza o el
          robot sin llenar el dataset de fotos repetidas.
Los dos terminan al llegar a --count fotos nuevas o con Ctrl+C.

Qué variar entre fotos: distancia (25-60 cm), ángulo, posición en la imagen (también
en las orillas), iluminación, fondo, y fotos con otros objetos que NO son piezas.
Captura con la misma cámara y resolución que usa el robot (640x360) y desde la pose
de trabajo (scan): el detector aprende de lo que ve.
"""
import argparse
import os
import queue
import select
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def changed(a, b, min_change):
    if a is None:
        return True
    return float(np.mean(cv2.absdiff(a, b))) > min_change


def read_keys(keys, stop):
    """Pone en keys cada tecla (terminal en modo cbreak) o cada línea (sin terminal)."""
    if not sys.stdin.isatty():
        for line in sys.stdin:
            if stop.is_set():
                return
            keys.put(line.strip()[:1] or ' ')
        keys.put('q')                        # se acabó la entrada
        return
    import termios
    import tty
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)                    # tecla por tecla, sin eco; Ctrl+C sigue andando
        while not stop.is_set():
            # os.read del descriptor, no sys.stdin.read(1): el búfer de Python se quedaría
            # con las teclas siguientes y select ya no las vería.
            ready, _, _ = select.select([fd], [], [], 0.1)
            if ready:
                data = os.read(fd, 64)
                if not data:
                    keys.put('q')            # se cerró la terminal
                    return
                for ch in data.decode('utf-8', errors='ignore'):
                    keys.put(ch)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


class Capture(Node):

    def __init__(self, args):
        super().__init__('capture_dataset')
        self.args = args
        self.out = os.path.expanduser(args.out)
        os.makedirs(self.out, exist_ok=True)
        self.bridge = CvBridge()
        self.saved = len([f for f in os.listdir(self.out) if f.endswith('.jpg')])
        self.target = self.saved + args.count
        self.last_t = 0.0
        self.last_small = None
        self.done = False
        self.shot_after = None               # modo --key: guardar el primer cuadro posterior
        self.images = 0
        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)
        how = 'espacio = foto, q = terminar' if args.key else 'Ctrl+C para terminar'
        print(f'Guardando en {self.out} (ya hay {self.saved}); meta {self.target}. {how}.',
              flush=True)

    def save(self, img):
        name = f'{self.args.prefix}_{time.strftime("%Y%m%d_%H%M%S")}_{self.saved:04d}.jpg'
        cv2.imwrite(os.path.join(self.out, name), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.saved += 1
        print(f'[{self.saved}/{self.target}] {name}', flush=True)
        if self.saved >= self.target:
            self.done = True

    def on_image(self, msg):
        now = time.monotonic()
        self.images += 1
        if self.done:
            return
        if self.args.key:
            if self.shot_after is not None and now > self.shot_after:
                self.shot_after = None
                self.save(self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'))
            return
        if now - self.last_t < self.args.every:
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        small = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (80, 45))
        if not changed(self.last_small, small, self.args.min_change):
            return
        self.save(img)
        self.last_t = now
        self.last_small = small

    def key(self, ch):
        if ch in ('q', 'Q', '\x1b'):
            self.done = True
        elif self.shot_after is None:
            self.shot_after = time.monotonic() + 0.05
        else:
            print('  (todavía guardando la anterior)', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='~/amr_train/dataset/images')
    ap.add_argument('--topic', default='/camera/color/image_raw')
    ap.add_argument('--key', action='store_true', help='una foto por tecla (q termina)')
    ap.add_argument('--every', type=float, default=1.0, help='modo auto: s mínimos entre fotos')
    ap.add_argument('--count', type=int, default=200, help='fotos nuevas en esta corrida')
    ap.add_argument('--min-change', type=float, default=4.0,
                    help='modo auto: diferencia media de grises (0-255) para otra foto')
    ap.add_argument('--prefix', default='img')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Capture(args)
    keys, stop = queue.Queue(), threading.Event()
    reader = threading.Thread(target=read_keys, args=(keys, stop), daemon=True)
    if args.key:
        reader.start()
    warned = False
    t0 = time.monotonic()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
            while not keys.empty():
                node.key(keys.get())
            if not warned and node.images == 0 and time.monotonic() - t0 > 5.0:
                print(f'  sin imágenes en {args.topic} (¿camera.launch corriendo?)', flush=True)
                warned = True
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if reader.is_alive():
            reader.join(timeout=1.0)         # restaura la terminal antes de salir
        print(f'{node.saved} imágenes en {node.out}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
