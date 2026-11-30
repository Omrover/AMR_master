"""Guarda imágenes de la cámara del brazo para el dataset del detector.

    ros2 run amr_perception capture_dataset --out ~/dataset/piezas/sesion1 --count 150
    ros2 run amr_perception capture_dataset --out ~/dataset/piezas/sesion2 --every 0.5

Guarda un JPEG cada --every segundos, pero solo si la imagen cambió (diferencia media
de grises > --min-change sobre una versión chica). Así puedes ir moviendo la pieza, el
robot o el brazo sin llenar el dataset de fotos repetidas. Termina al llegar a --count
o con Ctrl+C.

Qué variar entre fotos: distancia (25-60 cm), ángulo, posición en la imagen (también
en las orillas), giro de la pieza, iluminación, fondo, y fotos con varias piezas o con
otros objetos que NO son piezas. Captura con la misma cámara y resolución que usa el
robot (640x360): el detector aprende de lo que ve.
"""
import argparse
import os
import sys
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
        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)
        print(f'Guardando en {self.out} (ya hay {self.saved}); meta {self.target}. '
              f'Ctrl+C para terminar.', flush=True)

    def on_image(self, msg):
        now = time.monotonic()
        if self.done or now - self.last_t < self.args.every:
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        small = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (80, 45))
        if not changed(self.last_small, small, self.args.min_change):
            return
        name = f'{self.args.prefix}_{time.strftime("%Y%m%d_%H%M%S")}_{self.saved:04d}.jpg'
        cv2.imwrite(os.path.join(self.out, name), img, [cv2.IMWRITE_JPEG_QUALITY, 95])
        self.saved += 1
        self.last_t = now
        self.last_small = small
        print(f'[{self.saved}/{self.target}] {name}', flush=True)
        if self.saved >= self.target:
            self.done = True


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='~/dataset/piezas/raw')
    ap.add_argument('--topic', default='/camera/color/image_raw')
    ap.add_argument('--every', type=float, default=1.0, help='s mínimos entre fotos')
    ap.add_argument('--count', type=int, default=200, help='fotos nuevas en esta corrida')
    ap.add_argument('--min-change', type=float, default=4.0,
                    help='diferencia media de grises (0-255) para guardar otra foto')
    ap.add_argument('--prefix', default='img')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Capture(args)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'{node.saved} imágenes en {node.out}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
