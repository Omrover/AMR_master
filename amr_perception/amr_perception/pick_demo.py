"""Detectar y agarrar: scan -> detect_object -> pick_object -> place_object.

    ros2 run amr_perception pick_demo --target tag:1 --detect-only --repeat 10   # precisión
    ros2 run amr_perception pick_demo --target bottle                 # pregunta antes de mover
    ros2 run amr_perception pick_demo --target bottle --place back    # la deja donde estaba
    ros2 run amr_perception pick_demo --target bottle --place tray --yes

Necesita arm_server (move_arm, pick_object, place_object) y object_localizer
(detect_object) corriendo; con --target de una clase de la red, también el detector.

--detect-only --repeat N llama N veces a detect_object sin mover nada e imprime la
media y la dispersión de la posición: es la prueba de precisión contra cinta y la de
estabilidad (con el brazo quieto la dispersión debe ser de pocos mm).
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from amr_interfaces.action import MoveArm, PickObject, PlaceObject
from amr_interfaces.srv import DetectObject


class Demo(Node):

    def __init__(self):
        super().__init__('pick_demo')
        self.move = ActionClient(self, MoveArm, 'move_arm')
        self.pick = ActionClient(self, PickObject, 'pick_object')
        self.place = ActionClient(self, PlaceObject, 'place_object')
        self.detect_cli = self.create_client(DetectObject, 'detect_object')

    def action(self, client, name, goal, timeout=120.0):
        if not client.wait_for_server(timeout_sec=10.0):
            return False, f'sin acción {name} (¿arm_server corriendo?)'

        def feedback(msg):
            fb = msg.feedback
            stage = getattr(fb, 'stage', '')
            if stage:
                print(f'   .. {stage} {getattr(fb, "progress", 0.0):.0%}', flush=True)

        fut = client.send_goal_async(goal, feedback_callback=feedback)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False, 'meta rechazada'
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=timeout)
        if rf.result() is None:
            gh.cancel_goal_async()
            return False, 'timeout'
        r = rf.result().result
        return r.success, r.message

    def detect(self, target, min_conf, timeout):
        if not self.detect_cli.wait_for_service(timeout_sec=5.0):
            return None, 'sin servicio detect_object (¿object_localizer corriendo?)'
        req = DetectObject.Request(target_class=target, min_confidence=float(min_conf),
                                   timeout_s=float(timeout))
        fut = self.detect_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout + 5.0)
        r = fut.result()
        if r is None:
            return None, 'sin respuesta'
        return (r if r.success else None), r.message


def xyz(pose):
    p = pose.pose.position
    return np.array([p.x, p.y, p.z])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--target', default='',
                    help="clase ('bottle'), 'tag', 'tag:1'; '' = cualquiera")
    ap.add_argument('--min-conf', type=float, default=0.5)
    ap.add_argument('--timeout', type=float, default=5.0, help='s por detección')
    ap.add_argument('--no-scan', action='store_true', help='no mover el brazo a scan antes')
    ap.add_argument('--settle', type=float, default=1.0, help='s quieto en scan antes de ver')
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--repeat', type=int, default=1, help='detecciones para promediar')
    ap.add_argument('--detect-only', action='store_true')
    ap.add_argument('--place', choices=['none', 'tray', 'back'], default='none',
                    help='tray = bandeja del robot; back = donde estaba')
    ap.add_argument('--yes', action='store_true', help='no preguntar antes de agarrar')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    n = Demo()
    try:
        if not args.no_scan:
            ok, msg = n.action(n.move, 'move_arm', MoveArm.Goal(
                mode=MoveArm.Goal.NAMED, named_pose='scan', velocity_scale=float(args.speed)))
            print(f'scan: {"OK" if ok else "FALLÓ"} {msg}', flush=True)
            if not ok:
                sys.exit(1)
            time.sleep(args.settle)

        found = []
        for i in range(max(args.repeat, 1)):
            r, msg = n.detect(args.target, args.min_conf, args.timeout)
            print(f'[{i + 1}] {msg}', flush=True)
            if r is not None:
                found.append(r)
        if not found:
            sys.exit(1)
        pts = np.array([xyz(r.pose) for r in found])
        mean = pts.mean(axis=0)
        frame = found[-1].pose.header.frame_id
        print(f'posición media en {frame}: x {mean[0]:.4f}  y {mean[1]:.4f}  z {mean[2]:.4f} m'
              f'  ({len(found)}/{max(args.repeat, 1)} detecciones)')
        if len(found) > 1:
            spread = (pts.max(axis=0) - pts.min(axis=0)) * 1000.0
            std = np.linalg.norm(pts.std(axis=0)) * 1000.0
            print(f'dispersión (max-min): x {spread[0]:.1f}  y {spread[1]:.1f}  '
                  f'z {spread[2]:.1f} mm; std {std:.1f} mm')
        print(f'distancia horizontal desde base_footprint: {math.hypot(mean[0], mean[1]):.3f} m')
        if args.detect_only:
            return

        target = found[-1].pose
        target.pose.position.x, target.pose.position.y, target.pose.position.z = \
            (float(v) for v in mean)
        if not args.yes:
            ans = input('¿Agarrar ahí? [s/N] ').strip().lower()
            if ans not in ('s', 'si', 'sí', 'y', 'yes'):
                print('cancelado')
                return
        cls = found[-1].detection.results[0].hypothesis.class_id \
            if found[-1].detection.results else args.target
        ok, msg = n.action(n.pick, 'pick_object', PickObject.Goal(
            source=PickObject.Goal.FROM_POSE, object_pose=target, object_class=cls))
        print(f'pick: {"OK" if ok else "FALLÓ"} {msg}', flush=True)
        if not ok:
            sys.exit(1)
        if args.place == 'tray':
            ok, msg = n.action(n.place, 'place_object',
                               PlaceObject.Goal(target=PlaceObject.Goal.TO_TRAY))
        elif args.place == 'back':
            ok, msg = n.action(n.place, 'place_object', PlaceObject.Goal(
                target=PlaceObject.Goal.TO_POSE, place_pose=target))
        else:
            return
        print(f'place: {"OK" if ok else "FALLÓ"} {msg}', flush=True)
        sys.exit(0 if ok else 1)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
