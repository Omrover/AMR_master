"""cell_monitor: lo que importa del robot en una sola terminal (celda_completa.launch.py).

    ros2 run amr_cell cell_monitor            # solo (también lo lanza celda_completa)

Imprime, con hora y etiqueta:
  LISTO   cada parte cuando aparece: MCU, LiDAR, cámara, localización, Nav2, brazo,
          detector, celda; y un resumen cuando está todo.
  MCU     cambios de estado, paro y fallas (decodificadas); reinicios de la Tlaloc.
  BAT     tensión al arrancar, cada 5 min y al cambiar de nivel (OK/BAJA/CRITICA).
  LOC     localización perdida/recuperada; si no hay pose inicial, cómo darla.
  RUTINA  cada paso de la rutina de la celda (/mission/state) con su detalle.
  CELDA   lo que informa optix_bridge (comandos de Optix, metas, dónde deja la pieza).
  NAV     metas de Nav2 que empiezan, llegan o fallan.
  WARN/ERROR de cualquier nodo, sin repetir el mismo mensaje en 15 s, con una pista
          de qué hacer cuando se conoce la causa.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time

from amr_cell.monitor_rules import (Dedup, LEVELS, battery_level, decode_faults, dedup_key,
                                   hint_for, rosout_wanted)


class Monitor(Node):

    def __init__(self):
        super().__init__('cell_monitor')
        d = self.declare_parameter
        d('percepcion', True)
        d('loc_hint_after_s', 25.0)
        d('detector_hint_after_s', 60.0)
        self.t0 = time.monotonic()
        self.ready = {}
        self.all_ready = False
        self.dedup = Dedup()
        self.mcu = None
        self.boot = None
        self.bat_level = None
        self.bat_t = 0.0
        self.loc = None
        self.loc_hinted = False
        self.det_hinted = False
        self.scan_t = None
        self.scan_warned = False
        self.mission = None

        from amr_interfaces.msg import LlcStatus, MissionState
        from rcl_interfaces.msg import Log
        from sensor_msgs.msg import BatteryState, Image, LaserScan
        from tf2_ros import Buffer, TransformListener
        from vision_msgs.msg import Detection2DArray
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        rosout = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(LlcStatus, 'llc/status', self.on_llc, latched)
        self.create_subscription(BatteryState, 'battery_state', self.on_batt, latched)
        self.create_subscription(MissionState, 'mission/state', self.on_mission, latched)
        self.create_subscription(Log, '/rosout', self.on_log, rosout)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.cam_sub = self.create_subscription(Image, '/camera/color/image_raw', self.on_cam,
                                                qos_profile_sensor_data)
        self.det_sub = None
        if self.get_parameter('percepcion').value:
            self.det_sub = self.create_subscription(Detection2DArray, 'detections',
                                                    self.on_det, 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

        from rclpy.action import ActionClient
        from amr_interfaces.action import MoveArm
        from amr_interfaces.srv import DetectObject
        from nav2_msgs.action import NavigateToPose
        self.waits = [('Nav2', ActionClient(self, NavigateToPose, 'navigate_to_pose')),
                      ('Brazo', ActionClient(self, MoveArm, 'move_arm'))]
        if self.get_parameter('percepcion').value:
            self.waits.append(('Localizador', self.create_client(DetectObject,
                                                                 'detect_object')))
        self.create_timer(1.0, self.tick)
        self.say('MONITOR', 'esperando las partes del robot (los logs completos de cada una '
                            'quedan en ~/.ros/log)')

    # ------------------------------------------------------------------ salida

    def say(self, tag, text):
        print(f'{time.strftime("%H:%M:%S")} {tag:<7} {text}', flush=True)

    def mark_ready(self, part, detail=''):
        if self.ready.get(part):
            return
        self.ready[part] = True
        self.say('LISTO', f'{part}{": " + detail if detail else ""}')

    # ------------------------------------------------------------------ entradas

    def on_llc(self, m):
        if self.boot is not None and m.boot_id and m.boot_id != self.boot:
            self.say('MCU', f'la Tlaloc se REINICIÓ (boot {m.boot_id[:6]}): el brazo queda '
                            'sin calibrar')
        if m.boot_id:
            self.boot = m.boot_id
        faults = decode_faults(m.faults)
        key = (m.state, m.estop, m.faults, m.link_live)
        if key == self.mcu:
            return
        first = self.mcu is None
        self.mcu = key
        txt = f'estado {m.state}'
        if m.estop:
            txt += ', PARO activo'
        if not m.link_live:
            txt += ', SIN ENLACE con la Tlaloc'
        txt += f', fallas: {", ".join(faults)}' if faults else ', sin fallas'
        if first:
            self.mark_ready('MCU', txt)
        else:
            self.say('MCU', txt)

    def on_batt(self, m):
        lvl = battery_level(m.voltage)
        now = time.monotonic()
        if lvl != self.bat_level or now - self.bat_t > 300.0:
            if lvl != self.bat_level and lvl in ('BAJA', 'CRITICA'):
                tail = ': cargar o cambiar la batería (puede reiniciar la electrónica)'
            else:
                tail = ''
            self.say('BAT', f'{m.voltage:.1f} V ({lvl}){tail}')
            self.bat_level, self.bat_t = lvl, now

    def on_scan(self, _):
        self.scan_t = time.monotonic()
        if self.scan_warned:
            self.say('LIDAR', 'vuelve a llegar /scan')
            self.scan_warned = False
        self.mark_ready('LiDAR')

    def on_cam(self, _):
        self.mark_ready('Cámara')       # la suscripción se quita en tick()

    def on_det(self, _):
        self.mark_ready('Detector (NCS1)')

    def on_mission(self, m):
        key = (m.stage_name, m.detail)
        if key == self.mission:
            return
        self.mission = key
        self.mark_ready('Celda (optix_bridge)')
        self.say('RUTINA', f'{m.stage_name or "-"}: {m.detail}' if m.detail else
                 (m.stage_name or '-'))

    def on_log(self, m):
        if m.name == self.get_name() or not rosout_wanted(m.name, m.level, m.msg):
            return
        if not self.dedup.fresh(dedup_key(m.name, m.msg), time.monotonic()):
            return
        if m.name == 'optix_bridge' and m.level < 30:
            tag = 'CELDA'
        elif m.name in ('bt_navigator', 'collision_monitor') and m.level < 30:
            tag = 'NAV'
        else:
            tag = LEVELS.get(m.level, str(m.level))
        self.say(tag, f'[{m.name}] {m.msg[:220]}')
        hint = hint_for(m.msg)
        if hint:
            self.say('', f'  -> {hint}')

    # ------------------------------------------------------------------ periódico

    def tick(self):
        now = time.monotonic()
        up = now - self.t0
        # solo hacía falta saber que llegan (las imágenes cuestan deserializarlas)
        if self.cam_sub is not None and self.ready.get('Cámara'):
            self.destroy_subscription(self.cam_sub)
            self.cam_sub = None
        if self.det_sub is not None and self.ready.get('Detector (NCS1)'):
            self.destroy_subscription(self.det_sub)
            self.det_sub = None
        for part, cli in self.waits:
            ok = cli.server_is_ready() if hasattr(cli, 'server_is_ready') \
                else cli.service_is_ready()
            if ok:
                self.mark_ready(part)
        self.check_loc(up)
        if self.scan_t is not None and now - self.scan_t > 3.0 and not self.scan_warned:
            self.say('LIDAR', 'no llega /scan desde hace 3 s')
            self.scan_warned = True
        if (self.det_sub is not None and not self.det_hinted
                and up > self.get_parameter('detector_hint_after_s').value):
            self.det_hinted = True
            self.say('PERC', 'el detector no publica /detections: ¿corre la NCS1? '
                             'ros2 run amr_perception ncs_server_docker --model '
                             '~/amr_models/piezas.xml')
        needed = ['MCU', 'LiDAR', 'Cámara', 'Localización', 'Nav2', 'Brazo',
                  'Celda (optix_bridge)']
        if not self.all_ready and all(self.ready.get(n) for n in needed):
            self.all_ready = True
            self.say('LISTO', '=== robot listo: mandar comandos desde Optix o con '
                              '`ros2 run amr_cell optix_sim` ===')

    def check_loc(self, up):
        try:
            tf = self.tf.lookup_transform('map', 'base_footprint', Time())
        except Exception:  # noqa: BLE001 - sin map todavía
            tf = None
        ok = False
        if tf is not None:
            age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            ok = age < 2.0
        if ok and self.loc is not True:
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y),
                                          1 - 2 * (q.y * q.y + q.z * q.z)))
            txt = f'robot en ({t.x:.2f}, {t.y:.2f}, {yaw:.0f}°) del mapa'
            if self.loc is None:
                self.mark_ready('Localización', txt)
            else:
                self.say('LOC', f'recuperada: {txt}')
        elif not ok and self.loc is True:
            self.say('LOC', 'PERDIDA (TF map -> base_footprint vieja o ausente)')
        if not ok and self.loc is None and not self.loc_hinted \
                and up > self.get_parameter('loc_hint_after_s').value:
            self.loc_hinted = True
            self.say('LOC', 'sin localización: en RViz, "2D Pose Estimate" en tu punto de '
                            'arranque')
        if ok or self.loc is not None:
            self.loc = ok


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
