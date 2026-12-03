"""Recorre poses alrededor de una pose central con el tablero a la vista y captura.

    ros2 run amr_perception handeye_sequence                 # alrededor de scan
    ros2 run amr_perception handeye_sequence --center 3.1416 1.0472 -0.9076 0.1745 --scale 0.7
    ros2 run amr_perception handeye_sequence --dry-run       # solo imprime las poses

Sin --center usa la pose `scan` de arm_server.yaml (el instalado de amr_arm_control):
si cambias scan, la calibración se centra sola en la nueva. Calibra alrededor de la pose
de trabajo: el error del brazo (~1°) crece al alejarse de ella.

Necesita arm_server (move_arm, que revisa colisiones con MoveIt) y handeye corriendo.
Mueve q1 (giro alrededor de la vertical) y q2/q3/q4 (giro alrededor del eje
horizontal): un brazo de 4 GDL solo gira en esos dos ejes, y con los dos basta para
la calibración siempre que los giros sean de ~15° o más. Si en alguna pose el
tablero no se ve, la salta y sigue. Al final llama a solve.
"""
import argparse
import math
import os
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger

from amr_interfaces.action import MoveArm

SCAN = [math.pi, 1.2217, -1.7453, 1.1345]   # respaldo si no se encuentra arm_server.yaml

# (dq1, dq2, dq3, dq4) en rad, antes de multiplicar por --scale.
OFFSETS = [
    (0.0, 0.0, 0.0, 0.0),
    (0.25, 0.0, 0.0, 0.0), (-0.25, 0.0, 0.0, 0.0),
    (0.0, 0.0, 0.0, 0.25), (0.0, 0.0, 0.0, -0.25),
    (0.2, 0.0, 0.0, 0.2), (-0.2, 0.0, 0.0, -0.2),
    (0.2, 0.0, 0.0, -0.2), (-0.2, 0.0, 0.0, 0.2),
    (0.0, 0.1, -0.1, 0.0), (0.0, -0.1, 0.1, 0.0),
    (0.15, 0.1, 0.0, -0.15), (-0.15, -0.08, 0.0, 0.15),
    (0.1, 0.08, 0.12, -0.2), (-0.1, -0.06, -0.1, 0.2),
]


def scan_from_config():
    """(q de `scan` en el arm_server.yaml instalado, ruta) o (SCAN, None)."""
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('amr_arm_control'), 'config',
                            'arm_server.yaml')
        with open(path, encoding='utf-8') as f:
            q = yaml.safe_load(f)['arm_server']['ros__parameters']['poses']['scan']
        return [float(v) for v in q], path
    except Exception:  # noqa: BLE001 - sin el paquete o sin la pose: el valor fijo
        return list(SCAN), None


def poses(center, scale):
    return [[c + scale * d for c, d in zip(center, off)] for off in OFFSETS]


class Sequence(Node):

    def __init__(self):
        super().__init__('handeye_sequence')
        self.move = ActionClient(self, MoveArm, 'move_arm')
        self.capture = self.create_client(Trigger, 'handeye/capture')
        self.solve = self.create_client(Trigger, 'handeye/solve')

    def call(self, cli, timeout=15.0):
        if not cli.wait_for_service(timeout_sec=5.0):
            return False, f'sin servicio {cli.srv_name}'
        fut = cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        r = fut.result()
        return (r.success, r.message) if r else (False, 'sin respuesta')

    def go(self, q, speed):
        if not self.move.wait_for_server(timeout_sec=10.0):
            return False, 'sin acción move_arm'
        goal = MoveArm.Goal(mode=MoveArm.Goal.JOINT, joint_positions=[float(v) for v in q],
                            velocity_scale=float(speed))
        fut = self.move.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return False, 'meta rechazada'
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=120.0)
        if rf.result() is None:
            return False, 'timeout'
        r = rf.result().result
        return r.success, r.message


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--center', type=float, nargs=4, default=None, metavar='Q',
                    help='pose central (rad); por defecto `scan` de arm_server.yaml')
    ap.add_argument('--scale', type=float, default=1.0,
                    help='multiplica los desplazamientos (menos de 1 si el tablero se sale)')
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--settle', type=float, default=1.5, help='s de espera antes de capturar')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if args.center is None:
        args.center, path = scan_from_config()
        print(f'centro: scan de {path or "valor fijo (no encontré arm_server.yaml)"} = '
              f'{[round(v, 3) for v in args.center]}', flush=True)
    plan = poses(args.center, args.scale)
    if args.dry_run:
        for i, q in enumerate(plan, 1):
            print(i, [round(v, 3) for v in q])
        return
    rclpy.init()
    n = Sequence()
    ok_count = 0
    try:
        for i, q in enumerate(plan, 1):
            ok, msg = n.go(q, args.speed)
            if not ok:
                print(f'[{i}/{len(plan)}] no llegó ({msg}); sigo', flush=True)
                continue
            time.sleep(args.settle)
            ok, msg = n.call(n.capture)
            ok_count += ok
            print(f'[{i}/{len(plan)}] {"OK " if ok else "-- "}{msg}', flush=True)
        n.go(args.center, args.speed)
        if ok_count < 5:
            print(f'solo {ok_count} muestras: acerca/centra el tablero o baja --scale')
            sys.exit(1)
        ok, msg = n.call(n.solve, timeout=60.0)
        print(('SOLVE ' if ok else 'FALLÓ ') + msg, flush=True)
        sys.exit(0 if ok else 1)
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
