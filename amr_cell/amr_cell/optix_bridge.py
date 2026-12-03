"""optix_bridge: la celda (FactoryTalk Optix) manda al AMR por MQTT y el AMR le reporta.

    ros2 launch amr_cell optix.launch.py                          # broker real de Optix
    ros2 launch amr_cell optix.launch.py sim:=true                # broker local + optix_sim

Contrato y rutina: CELL_CONTRACT.md (adaptado de celda_man/optix_bridge.py, que era de
otro robot). Optix publica comandos en <prefijo>/comando (INICIAR, DETENER, ARMAR,
IR_A + Zona, PIEZA_LISTA, MESA_LIBRE, ESTADO); el AMR publica <prefijo>/estado cada
0.5 s (retenido, con LWT) y <prefijo>/pieza_entregada en cada entrega.

La lógica vive en routine.Routine (pura, probada sin ROS). Este nodo:
  - junta el estado del robot: /llc/status (paro, falla, enlace), /battery_state,
    TF map -> base_footprint (pose y localización);
  - ejecuta los pasos en un hilo, cancelables:
      navegar   Nav2 navigate_to_pose a zonas.yaml; CARGA con dock_robot si hay dock
      RECOGER   move_arm scan -> detect_object -> pick_object -> move_arm carry
                (con reintentos); carry: tray -> place_object TO_TRAY -> stow
      DEJAR     place_object TO_POSE (UR3: dejar y mesa_z de zonas.yaml, o drop_pose)
                -> stow
    con navegacion_real / brazo_simulado en false/true se simulan con un tiempo;
  - publica /mission/state para verlo desde ROS.
Nunca publica velocidades. DETENER cancela la navegación y la acción del brazo.
"""
import math
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState, CameraInfo, Image, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from amr_cell import approach
from amr_cell import optix
from amr_cell import relocalize as rl
from amr_cell.mqtt_support import make_client
from amr_cell.routine import DETENIDA, EJECUTANDO, Routine
from amr_interfaces.action import MoveArm, PickObject, PlaceObject
from amr_interfaces.msg import LlcStatus, MissionState
from amr_interfaces.srv import DetectObject

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
STAGES = {
    'YENDO_A_INICIO': MissionState.NAVIGATING_PICKUP,
    'REGRESANDO_A_INICIO': MissionState.NAVIGATING_PICKUP,
    'RECOGIENDO_PIEZA': MissionState.PICKING,
    'YENDO_A_UR3': MissionState.NAVIGATING_DROPOFF,
    'DEJANDO_PIEZA': MissionState.PLACING,
    'YENDO_A_CARGA': MissionState.DOCKING,
    'EN_CARGA': MissionState.WAITING_BATTERY,
}


class StepError(Exception):
    pass


class Step(object):
    """Un paso en ejecución: su propio aviso de cancelación y la meta activa."""

    def __init__(self, token):
        self.token = token
        self.cancel = threading.Event()
        self.gh = None


class Cancelled(Exception):
    pass


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OptixBridge(Node):

    def __init__(self):
        super().__init__('optix_bridge')
        d = self.declare_parameter
        d('credentials_file', '~/.config/tlaloc/optix.env')    # '' = broker_host sin auth
        d('broker_host', '127.0.0.1')
        d('broker_port', 18883)
        d('topic_prefix', '')       # '' = el AMR_ID de credentials_file (amr1, amr2), si no 'amr'
        d('client_id', '')          # '' = TLALOC_<AMR_ID>_NUC (único en el broker)
        d('navegacion_real', False)
        # Navegación asistida (3 dic, IMU dañada): en vez de Nav2, el operador lleva el robot
        # con teleop a la marca de la zona y confirma con el servicio optix_bridge/llegue.
        d('nav_manual', False)
        # Protocolo de la celda (3 dic, MoMA_Conexion_Optix/LEEME.md): 'fili' = EmpezarRutina /
        # DetenerRutina (bool, por flanco), una rutina completa por flanco, y salida Rutina /
        # Paso / Ciclos / Respuesta / PiezaEntregada. 'clasico' = INICIAR, PIEZA_LISTA, ...
        d('protocolo', 'clasico')
        d('nav_manual_timeout_s', 900.0)
        d('brazo_simulado', True)
        d('t_sim_nav_s', 6.0)
        d('t_sim_brazo_s', 4.0)
        d('zonas_archivo', '~/maps/zonas.yaml')
        d('map_frame', 'map')
        d('base_frame', 'base_footprint')
        d('loc_max_age_s', 2.0)
        d('carga_dock_id', '')               # '' = solo navegar a CARGA
        d('dock_type', 'dummy_dock')
        d('nav_timeout_s', 180.0)
        d('piece_class', '')                 # target de detect_object ('' = cualquiera)
        d('min_confidence', 0.5)
        d('detect_timeout_s', 5.0)
        d('scan_settle_s', 1.0)
        d('carry', 'gripper')                # gripper | tray
        d('carry_pose', 'carry')             # pose con la pieza en el gripper al navegar
        d('drop_pose', [0.14, -0.50, 0.55])  # base_footprint; respaldo sin zonas.yaml UR3
        # 3 dic: las mesas quedan a la DERECHA del robot (-y) y la scan mira hacia allá
        # (q1 = 90°); al UR3 también pasa por scan antes de dejar (camino conocido).
        d('scan_antes_de_dejar', True)
        # Pose del brazo para navegar SIN pieza (3 dic): dock_view queda dentro del
        # contorno del robot; con stow el brazo rozó la mesa de INICIO en el camino.
        d('pose_viaje', 'dock_view')
        # 3 dic: la aproximación final al UR3 se atora en los últimos cm. Si Nav2 falla
        # cerca de la zona, se da por llegado; el punto de dejar lo da la cámara (la cruz
        # roja de la mesa), así que unos cm de error del robot no importan.
        # Acercamiento final con el LiDAR (13:45): Nav2 llega a un punto de espera
        # acerc_retiro_m más lejos de la mesa; luego el robot se alinea paralelo al borde
        # que ve a su derecha y se desliza hasta la distancia de la zona (medida al grabarla).
        # Punto intermedio del regreso a INICIO (x, y en map): evita el pasillo de atrás,
        # donde el piso hace patinar una llanta. [0, 0] = sin punto intermedio.
        d('via_regreso', [0.0, 0.0])
        d('via_ida', [0.0, 0.0])             # igual, de INICIO al UR3 (14:40: se atoró arriba)
        d('acercamiento_lidar', True)
        d('acerc_retiro_m', 0.15)
        d('acerc_inicio_m', 0.37)            # centro del robot al borde de la mesa de INICIO
        d('acerc_ur3_m', 0.33)               # ... al tablero/borde del UR3
        d('acerc_timeout_s', 25.0)
        d('llegada_cercana_m', 0.30)
        d('llegada_cercana_deg', 20.0)
        d('dejar_en_cruz', True)
        d('mesa_camara_ur3', 0.591)          # mesa del UR3 vista por la cámara (plano de la cruz)
        d('cruz_alcance_m', 0.62)            # radio máx. desde la base del brazo
        d('camara_color', '/camera/color/image_raw')
        d('camara_info', '/camera/color/camera_info')
        d('grasp_height', 0.045)             # m sobre la base de la pieza (respaldo)
        d('detect_attempts', 2)
        d('pick_attempts', 2)
        # Alturas fijas (2 dic): el agarre va a mesa de INICIO + altura_agarre, sin usar la z
        # de la cámara; la mesa del UR3 = INICIO + ur3_sobre_inicio (cinta: 630 - 572 mm).
        d('altura_agarre', 0.035)            # m sobre la mesa (cilindro de 69 mm: la mitad)
        d('mesa_inicio_z', 0.0)              # m en base_footprint; 0 = mesa_z de zonas.yaml
        d('ur3_sobre_inicio', 0.058)         # m; 0 = mesa_z de UR3 en zonas.yaml
        d('deteccion', True)                 # false = plan B: agarrar en pieza_fija
        d('pieza_fija', [0.14, -0.55])       # m en base_footprint (con deteccion: false)
        d('mesa_camara_inicio', 0.0)         # mesa de INICIO vista por la cámara; 0 = sin filtro
        d('pieza_min_sobre_mesa', 0.015)     # centro de la pieza al menos esto sobre esa mesa
        d('arm_speed', 0.5)
        d('arm_timeout_s', 120.0)
        d('battery_low_v', 21.0)
        d('battery_critical_v', 19.8)
        d('status_stale_s', 3.0)
        # Una falla del MCU (RoboClaw sin contestar, enlace) más corta que esto no detiene la
        # rutina: la RoboClaw 128 se pierde ~0.3 s al arrancar y vuelve sola (3 dic). El paro
        # de emergencia no se filtra: detiene siempre al instante.
        d('falla_tolerancia_s', 1.5)
        # Relocalización con el LiDAR (3 dic): AMCL arrastraba ~7° y 13 cm de error y el robot
        # llegaba girado o "dentro" de la mesa (Start occupied). Con el robot quieto, antes de
        # cada meta y al llegar, se alinea un escaneo con el mapa; si la corrección es buena y
        # mayor que el umbral se le manda a AMCL (/initialpose) y, al llegar, se reenvía la meta.
        d('relocalizar', True)
        d('reloc_scan_topic', 'scan_filtered')
        d('reloc_umbral_m', 0.03)
        d('reloc_umbral_deg', 1.5)
        d('reloc_ventana_m', 0.25)
        d('reloc_ventana_deg', 10.0)
        d('reloc_reintentos', 2)            # reenvíos de la meta al llegar con error
        # Si la ventana normal no alcanza (AMCL corrido > 25 cm: pasó en UR3, 3 dic), se
        # prueba una amplia; solo se acepta con >= 80 % del escaneo sobre el mapa.
        d('reloc_ventana_amplia_m', 0.6)
        d('reloc_ventana_amplia_deg', 30.0)
        d('recuperaciones', 2)              # pérdidas de localización recuperadas por traslado
        d('nav_reintentos', 2)              # si Nav2 falla: limpiar costmaps y otra vez
        # Vigilante (3 dic, tras un choque con AMCL perdido): mientras navega, cada segundo
        # mira qué fracción del escaneo cae sobre el mapa en la pose de AMCL; si queda por
        # debajo de loc_min_coincidencia durante loc_perdida_s, cancela Nav2 y detiene.
        d('loc_min_coincidencia', 0.45)
        d('loc_perdida_s', 3.0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.p = p

        self.routine = Routine()
        self.stations = optix.read_stations(p('zonas_archivo'))
        self.zones = {n: s['pose'] for n, s in self.stations.items() if s['pose'] is not None}
        self.held_z = None                   # z del agarre en INICIO (base_footprint)
        self.broker = self.broker_config()
        self.prefix = p('topic_prefix') or self.broker['amr_id'] or 'amr'
        self.topics = optix.topics(self.prefix)
        self.simulated = (not p('navegacion_real')) or p('brazo_simulado')
        self.lock = threading.Lock()
        self.llc = None
        self.t_llc = None
        self.batt = None
        self.t_batt = None
        self.pose = (0.0, 0.0, 0.0)
        self.loc_ok = False
        self.docked = False
        self.fault_filter = optix.Sostenida()
        self.fault_noted = False
        self.map_msg = None
        self.matcher = None
        self.scan = None
        self.watch_t = 0.0
        self.watch_bad_since = None
        self.fili_prev = None        # último EmpezarRutina (para el flanco false -> true)
        self.fili_run = False        # hay una rutina de EmpezarRutina en curso
        self.fili_falla = False      # la última rutina falló: hasta DetenerRutina = true
        self.fili_pieza = False      # PiezaEntregada
        self.fili_ciclos0 = 0
        self.arrived = threading.Event()
        self.waiting_zone = None

        cb = ReentrantCallbackGroup()
        self.create_subscription(LlcStatus, 'llc/status', self.on_llc, LATCHED, callback_group=cb)
        self.create_subscription(BatteryState, 'battery_state', self.on_batt, LATCHED,
                                 callback_group=cb)
        self.tf = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf, self, spin_thread=True)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.dock = ActionClient(self, DockRobot, 'dock_robot', callback_group=cb)
        self.undock = ActionClient(self, UndockRobot, 'undock_robot', callback_group=cb)
        self.move = ActionClient(self, MoveArm, 'move_arm', callback_group=cb)
        self.pick = ActionClient(self, PickObject, 'pick_object', callback_group=cb)
        self.place = ActionClient(self, PlaceObject, 'place_object', callback_group=cb)
        self.detect = self.create_client(DetectObject, 'detect_object', callback_group=cb)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, LATCHED, callback_group=cb)
        self.create_subscription(LaserScan, p('reloc_scan_topic'), self.on_scan,
                                 qos_profile_sensor_data, callback_group=cb)
        self.initialpose = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_service(Trigger, '~/llegue', self.on_llegue, callback_group=cb)
        self.color = None
        self.color_info = None
        self.create_subscription(Image, p('camara_color'),
                                 lambda m: setattr(self, 'color', m), qos_profile_sensor_data,
                                 callback_group=cb)
        self.create_subscription(CameraInfo, p('camara_info'),
                                 lambda m: setattr(self, 'color_info', m), 10, callback_group=cb)
        self.clear_cm = [self.create_client(ClearEntireCostmap, s, callback_group=cb) for s in
                         ('global_costmap/clear_entirely_global_costmap',
                          'local_costmap/clear_entirely_local_costmap')]
        self.mission_pub = self.create_publisher(MissionState, 'mission/state', LATCHED)

        # Pasos: cada uno en su hilo con su Step; el token descarta resultados de pasos
        # cancelados o reemplazados.
        self.token = 0
        self.current = None
        self.tls = threading.local()
        self.results = queue.Queue()
        self.inbox = queue.Queue()

        self.mqtt = self.connect_mqtt()
        timers = MutuallyExclusiveCallbackGroup()   # la rutina la tocan solo estos dos
        self.create_timer(0.1, self.cycle, callback_group=timers)
        self.create_timer(0.5, self.publish_state, callback_group=timers)
        if p('nav_manual'):
            self.get_logger().warn('NAVEGACIÓN ASISTIDA: el robot se lleva con teleop a cada '
                                   'zona y se confirma con: ros2 service call '
                                   '/optix_bridge/llegue std_srvs/srv/Trigger')
        sim = [n for n, on in (('navegación', not p('navegacion_real') and not p('nav_manual')),
                               ('brazo', p('brazo_simulado'))) if on]
        self.get_logger().info(
            f'optix_bridge: {self.topics["comando"]} <- Optix; SIMULADO: '
            f'{", ".join(sim) or "nada"}; zonas con coordenadas: '
            f'{", ".join(sorted(self.zones)) or "ninguna"}')

    # ------------------------------------------------------------------ MQTT

    def broker_config(self):
        p = self.p
        if p('credentials_file'):
            return optix.read_credentials(p('credentials_file'))
        return {'host': p('broker_host'), 'port': int(p('broker_port')), 'user': '',
                'password': '', 'amr_id': ''}

    def connect_mqtt(self):
        b = self.broker
        client_id = self.p('client_id') or f'TLALOC_{self.prefix.upper()}_NUC'
        client = make_client(client_id,
                             will=(self.topics['estado'], optix.payload({'Conectado': False}),
                                   1, True),
                             username=b['user'], password=b['password'])
        host, port = b['host'], b['port']
        client.on_connect = self.on_connect
        client.on_disconnect = self.on_disconnect
        client.on_message = lambda c, u, m: self.inbox.put((bytes(m.payload), bool(m.retain)))
        client.connect_async(host, port, 30)
        client.loop_start()
        self.get_logger().info(f'broker de la celda: {host}:{port} como {b["user"] or "anónimo"}'
                               f' ({client_id}), tópicos {self.prefix}/...')
        return client

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe(self.topics['comando'], qos=1)
            self.get_logger().info('conectado al broker de Optix')
        else:
            self.get_logger().error(f'el broker de Optix rechazó la conexión: rc={rc}')

    def on_disconnect(self, client, userdata, rc):
        if rc != 0:
            self.get_logger().warning(f'desconectado de Optix (rc={rc}); reintentando')

    # ------------------------------------------------------------------ estado del robot

    def on_llc(self, msg):
        with self.lock:
            self.llc, self.t_llc = msg, time.monotonic()

    def on_map(self, msg):
        with self.lock:
            self.map_msg, self.matcher = msg, None      # el matcher se arma al usarlo

    def on_scan(self, msg):
        self.scan = msg

    def relocalize(self, why):
        """Con el robot quieto: alinea el último escaneo con el mapa y, si es confiable y la
        diferencia con AMCL pasa el umbral, corrige AMCL. -> (distancia m, grados) corregidos,
        o None si no corrigió."""
        if not self.p('relocalizar') or not self.p('navegacion_real') or self.p('nav_manual'):
            return None
        t0 = self.get_clock().now()
        self.sleep(0.4)                        # un escaneo tomado ya quieto
        scan = self.scan
        if scan is None or Time.from_msg(scan.header.stamp) < t0:
            self.sleep(0.4)
            scan = self.scan
        got = None
        for _ in range(5):                     # la TF del instante del escaneo tarda un poco
            got = self.scan_vs_map(scan)
            if got is not None:
                break
            self.sleep(0.1)
        if got is None:
            self.get_logger().warn('relocalizar: sin /map, escaneo o TF')
            return None
        amcl, pts, m = got
        res = m.match(pts, amcl, float(self.p('reloc_ventana_m')),
                      float(self.p('reloc_ventana_deg')))
        ok, txt = rl.verdict(res)
        if not ok:      # la ventana normal no alcanzó: probar una amplia (solo >= 80 %)
            wide = m.match(pts, amcl, float(self.p('reloc_ventana_amplia_m')),
                           float(self.p('reloc_ventana_amplia_deg')))
            if wide['inliers'] >= 0.80 and rl.verdict(wide)[0]:
                res, ok = wide, True
                self.get_logger().warn(f'relocalizar ({why}): AMCL muy corrido; lo encontré '
                                       'con la ventana amplia')
        _, _, dist, dyaw = rl.correction(amcl, res['pose'])
        if not ok:
            if res['prior_inliers'] < float(self.p('loc_min_coincidencia')):
                raise StepError(f'localización perdida ({why}): solo '
                                f'{res["prior_inliers"] * 100:.0f} % del LiDAR coincide con el '
                                'mapa y no encuentro la pose cerca; no navego (relocalizar con '
                                'cell_teach localizar --pose X Y YAW)')
            self.get_logger().warn(f'relocalizar ({why}): no corrijo, {txt}')
            return None
        if dist < float(self.p('reloc_umbral_m')) and abs(dyaw) < float(self.p('reloc_umbral_deg')):
            self.get_logger().info(f'localización OK ({why}): LiDAR y AMCL a '
                                   f'{dist * 100:.1f} cm, {dyaw:+.1f}°')
            return None
        if (res['inliers'] < res['prior_inliers'] + 0.005 and dist < 0.08
                and abs(dyaw) < 3.0):
            # a lo largo de un pasillo el ajuste resbala unos cm sin mejorar: no es error
            self.get_logger().info(f'localización OK ({why}): {dist * 100:.1f} cm, '
                                   f'{dyaw:+.1f}° sin mejora clara ('
                                   f'{res["prior_inliers"] * 100:.0f} -> '
                                   f'{res["inliers"] * 100:.0f} %)')
            return None
        x, y, yaw = res['pose']
        out = PoseWithCovarianceStamped()
        out.header.frame_id = self.p('map_frame')
        out.header.stamp = scan.header.stamp
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.pose.pose.orientation.z = math.sin(yaw / 2.0)
        out.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.03 ** 2
        cov[35] = math.radians(2.0) ** 2
        out.pose.covariance = cov
        self.initialpose.publish(out)
        self.get_logger().warn(f'relocalicé ({why}): AMCL estaba a {dist * 100:.1f} cm y '
                               f'{dyaw:+.1f}° de lo que ve el LiDAR '
                               f'({res["prior_inliers"] * 100:.0f} -> '
                               f'{res["inliers"] * 100:.0f} % sobre el mapa)')
        self.sleep(1.0)                        # que AMCL publique la TF nueva
        return dist, dyaw

    def near_zone(self, zone):
        """(¿cerca?, distancia m, dyaw °) del robot (AMCL) a la zona."""
        if zone not in self.zones:
            return False, float('inf'), 0.0
        try:
            tf = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time())
        except TransformException:
            return False, float('inf'), 0.0
        x, y, yaw = self.zones[zone]
        d = math.hypot(tf.transform.translation.x - x, tf.transform.translation.y - y)
        dyaw = math.degrees(math.atan2(math.sin(yaw_of(tf.transform.rotation) - yaw),
                                       math.cos(yaw_of(tf.transform.rotation) - yaw)))
        ok = d <= float(self.p('llegada_cercana_m')) and \
            abs(dyaw) <= float(self.p('llegada_cercana_deg'))
        return ok, d, dyaw

    def find_red_cross(self):
        """Centro de la cruz roja de la mesa (imagen de color) en base_footprint, sobre el
        plano z = mesa_camara_ur3. -> ((x, y), texto) o (None, por qué)."""
        import numpy as np
        m, ci = self.color, self.color_info
        if m is None or ci is None:
            return None, 'sin imagen de color'
        arr = np.frombuffer(m.data, dtype=np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
        arr = arr.astype(np.int16)
        if m.encoding.lower().startswith('bgr'):
            arr = arr[:, :, ::-1]
        r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
        ys, xs = np.nonzero((r > 120) & (r > g + 60) & (r > b + 60))
        if len(xs) < 30:
            return None, f'no veo la cruz roja ({len(xs)} píxeles rojos)'
        u, v = float(np.median(xs)), float(np.median(ys))
        k = np.array(ci.k, dtype=np.float64).reshape(3, 3)
        sx, sy = m.width / float(ci.width), m.height / float(ci.height)
        ray = np.array([(u - k[0, 2] * sx) / (k[0, 0] * sx), (v - k[1, 2] * sy) / (k[1, 1] * sy),
                        1.0])
        try:
            tf = self.tf.lookup_transform(self.p('base_frame'), m.header.frame_id, Time())
        except TransformException as e:
            return None, f'sin TF de la cámara ({e})'
        q, t = tf.transform.rotation, tf.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        d = rot @ ray
        if d[2] >= -1e-3:
            return None, 'la cámara no mira hacia la mesa'
        s = (float(self.p('mesa_camara_ur3')) - t.z) / d[2]
        px, py = t.x + s * d[0], t.y + s * d[1]
        reach = math.hypot(px - 0.1194, py)
        if reach > float(self.p('cruz_alcance_m')):
            return None, f'la cruz está en ({px:.2f}, {py:.2f}), fuera de alcance ({reach:.2f} m)'
        return (float(px), float(py)), f'cruz roja en ({px:.3f}, {py:.3f}) ({len(xs)} px)'

    def clear_costmaps(self):
        for cli in self.clear_cm:
            if cli.service_is_ready():
                cli.call_async(ClearEntireCostmap.Request())
        self.sleep(0.5)

    def on_batt(self, msg):
        with self.lock:
            self.batt, self.t_batt = msg, time.monotonic()

    def fresh(self, t):
        return t is not None and time.monotonic() - t <= float(self.p('status_stale_s'))

    def robot(self):
        """(paro, falla, razón de bloqueo, nivel de batería, %, modo) con lo último recibido."""
        with self.lock:
            llc, t_llc, batt, t_batt = self.llc, self.t_llc, self.batt, self.t_batt
        estop, fault, blocked, modo = None, False, 'sin estado del MCU', 'DESCONOCIDO'
        if llc is not None and self.fresh(t_llc):
            estop = bool(llc.estop)
            fault = llc.state == 'fault' or not llc.link_live
            if estop:
                blocked, modo = 'paro de emergencia activo', 'BLOQUEADO'
            elif fault:
                blocked, modo = 'falla o sin enlace con el MCU', 'FALLA'
            else:
                blocked, modo = None, 'ARMADO'
        level, pct = 'SIN_DATO', -1
        if batt is not None and self.fresh(t_batt):
            level = optix.battery_level(batt.voltage, float(self.p('battery_low_v')),
                                        float(self.p('battery_critical_v')))
            if math.isfinite(batt.percentage):
                pct = int(round(batt.percentage * 100.0))
        return estop, fault, blocked, level, pct, modo

    def update_pose(self):
        """Pose en map si la localización está viva; si no, la última conocida."""
        for frame in (self.p('map_frame'), 'odom'):
            try:
                tf = self.tf.lookup_transform(frame, self.p('base_frame'), Time())
            except TransformException:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            self.pose = (round(t.x, 2), round(t.y, 2), round(math.degrees(yaw_of(q)), 1))
            age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
            self.loc_ok = frame == self.p('map_frame') and age <= float(self.p('loc_max_age_s'))
            return
        self.loc_ok = False

    # ------------------------------------------------------------------ ciclo

    def lasting_fault(self, fault):
        """La falla del MCU solo cuenta para detener la rutina si dura falla_tolerancia_s."""
        now = time.monotonic()
        lasting = self.fault_filter.update(fault, now, float(self.p('falla_tolerancia_s')))
        busy = self.routine.rutina != 'DETENIDA' or self.routine.step is not None
        if fault and not lasting and busy and not self.fault_noted:
            self.fault_noted = True
            self.get_logger().warn('falla del MCU: espero '
                                   f'{float(self.p("falla_tolerancia_s")):.1f} s a que se '
                                   'recupere antes de detener la rutina')
        if not fault and self.fault_noted:
            self.fault_noted = False
            self.get_logger().info('el MCU se recuperó de la falla: la rutina sigue')
        if lasting:
            self.fault_noted = False
        return lasting

    def fili_command(self, tags, retained, blocked, level):
        """Protocolo de la celda: EmpezarRutina / DetenerRutina."""
        acts = []
        r = self.routine
        cmd = str(tags.get('Comando', '') or '').strip().upper()   # texto plano (compat.)
        if cmd == 'INICIAR':
            tags = dict(tags, EmpezarRutina=True)
        elif cmd == 'DETENER':
            tags = dict(tags, DetenerRutina=True)
        if 'DetenerRutina' in tags and optix.truthy(tags['DetenerRutina']):
            en_falla = self.fili_falla
            self.fili_falla = False
            self.fili_run = False
            acts += r.command('DETENER')
            r.say('DetenerRutina: falla reconocida, se acepta EmpezarRutina otra vez' if en_falla
                  else 'DetenerRutina: OK, AMR detenido')
        if 'EmpezarRutina' in tags:
            val = optix.truthy(tags['EmpezarRutina'])
            edge = val and self.fili_prev is not True
            self.fili_prev = val
            if edge:
                if retained:
                    r.say('EmpezarRutina ignorado: llegó como mensaje retenido (al reconectar)')
                elif self.fili_falla:
                    r.say('EmpezarRutina ignorado: la rutina quedó en FALLA; revisar el robot y '
                          'mandar DetenerRutina = true')
                elif r.rutina != DETENIDA or r.step is not None or self.fili_run:
                    r.say('EmpezarRutina ignorado: hay una rutina en curso')
                else:
                    # la rutina supone que arranca en INICIO: si el robot está lejos, que
                    # primero navegue allá (con el acercamiento con LiDAR)
                    if self.p('navegacion_real') and not self.p('nav_manual'):
                        _, dist, _ = self.near_zone('INICIO')
                        if dist > 0.40:
                            r.zona_actual = 'EN_CAMINO'
                    acts += r.command('INICIAR', '', blocked=blocked, battery=level,
                                      zone_ok=self.zone_ok)
                    if r.rutina == EJECUTANDO:
                        self.fili_run = True
                        self.fili_ciclos0 = r.ciclos
                        self.fili_pieza = False
                        self.mqtt.publish(self.topics['pieza'],
                                          optix.payload({'PiezaEntregada': False}), qos=1,
                                          retain=True)
                        acts += r.command('PIEZA_LISTA')
                        acts += r.command('MESA_LIBRE')
                        r.say('EmpezarRutina: OK, rutina en curso')
        return acts

    def fili_after(self):
        """Una rutina por flanco: al volver a INICIO tras entregar, se detiene. Si la rutina
        se detuvo sin terminar (error), queda en FALLA."""
        r = self.routine
        if not self.fili_run:
            return []
        if r.ciclos > self.fili_ciclos0 and r.paso == 'ESPERANDO_PIEZA' and r.step is None:
            self.fili_run = False
            acts = r.stop('Rutina completa: en INICIO, esperando EmpezarRutina')
            r.paso = 'EN_INICIO'
            return acts
        if r.rutina == DETENIDA and r.step is None:
            self.fili_run = False
            self.fili_falla = True
            r.say(f'FALLA en {r.paso}: {r.respuesta}. Revisar el robot; DetenerRutina = true '
                  'para rearmar')
        return []

    def cycle(self):
        estop, fault, blocked, level, _, _ = self.robot()
        fault = self.lasting_fault(fault)
        self.update_pose()
        acts = []
        while True:
            try:
                raw, retained = self.inbox.get_nowait()
            except queue.Empty:
                break
            if len(raw) > optix.MAX_PAYLOAD:
                self.routine.say('Comando ignorado: mensaje demasiado grande')
                continue
            tags = optix.read(raw)
            if self.p('protocolo') == 'fili':
                self.get_logger().info(f'Optix: {tags}')
                acts += self.fili_command(tags, retained, blocked, level)
                continue
            cmd, zone = optix.command(tags)
            if not cmd:
                continue                       # Optix puede mandar otros tags
            self.get_logger().info(f'Optix: {cmd} {zone}'.strip())
            if cmd in ('INICIAR', 'IR_A'):
                self.reload_zones()            # lo enseñado con cell_teach, sin reiniciar
            acts += self.routine.command(cmd, zone, blocked=blocked, battery=level,
                                         zone_ok=self.zone_ok)
        while True:
            try:
                token, ok, detail = self.results.get_nowait()
            except queue.Empty:
                break
            if token == self.token:
                acts += self.routine.step_done(ok, detail)
        loc = self.loc_ok if self.p('navegacion_real') and not self.p('nav_manual') else True
        acts += self.routine.tick(estop, fault, loc, level)
        if self.p('protocolo') == 'fili':
            acts += self.fili_after()
        self.apply(acts)
        if self.routine.changed:
            self.publish_state()

    def reload_zones(self):
        try:
            st = optix.read_stations(self.p('zonas_archivo'))
        except Exception as e:  # noqa: BLE001 - un yaml roto no tumba el nodo
            self.get_logger().warn(f'no pude leer {self.p("zonas_archivo")}: {e}')
            return
        if st != self.stations:
            self.get_logger().info('zonas.yaml cambió: recargado')
        self.stations = st
        self.zones = {n: s['pose'] for n, s in st.items() if s['pose'] is not None}

    def on_llegue(self, req, res):
        zone = self.waiting_zone
        if zone is None:
            res.success, res.message = False, 'no hay un traslado esperando confirmación'
            return res
        self.arrived.set()
        res.success, res.message = True, f'OK: el robot está en {zone}'
        return res

    def zone_ok(self, zone):
        if not self.p('navegacion_real') or self.p('nav_manual'):
            return True
        if zone == 'CARGA' and self.p('carga_dock_id'):
            return True
        return zone in self.zones

    def apply(self, acts):
        for a in acts:
            if a[0] == 'cancel':
                self.cancel_step()
            elif a[0] == 'nav':
                self.start_step(self.do_nav, a[1])
            elif a[0] == 'arm':
                self.start_step(self.do_arm, a[1])
            elif a[0] == 'piece':
                if self.p('protocolo') == 'fili':
                    self.fili_pieza = True
                    self.mqtt.publish(self.topics['pieza'],
                                      optix.payload({'PiezaEntregada': True}), qos=1,
                                      retain=True)
                else:
                    self.mqtt.publish(self.topics['pieza'],
                                      optix.payload({'PiezaEntregada': a[1]}), qos=1)

    # ------------------------------------------------------------------ salida a Optix

    def publish_state(self):
        estop, _, _, level, pct, modo = self.robot()
        r = self.routine
        estado = {
            'Conectado': True,
            'Modo': modo,
            'EnMovimiento': r.busy(),
            'Paro': True if estop is None else estop,     # sin dato = paro, nunca false
            'LocalizacionOK': bool(self.loc_ok),
            'BateriaPct': pct,
            'BateriaNivel': level,
            'X': self.pose[0],
            'Y': self.pose[1],
            'Yaw': self.pose[2],
            'ZonaActual': r.zona_tag(),
        }
        # Lo simulado se marca: la guía de la celda pide no hacerlo pasar por real.
        rutina = {'Rutina': r.rutina, 'Paso': r.paso, 'Ciclos': r.ciclos,
                  'Respuesta': ('[SIM] ' if self.simulated else '') + r.respuesta}
        if self.p('protocolo') == 'fili':
            estado = {'Conectado': True}
            rutina = {'Rutina': 'FALLA' if self.fili_falla else
                      ('EJECUTANDO' if (self.fili_run or r.step is not None) else 'DETENIDA'),
                      'Paso': r.paso, 'Ciclos': r.ciclos,
                      'Respuesta': ('[SIM] ' if self.simulated else '') + r.respuesta,
                      'PiezaEntregada': bool(self.fili_pieza)}
        self.mqtt.publish(self.topics['estado'], optix.payload(estado), qos=1, retain=True)
        self.mqtt.publish(self.topics['rutina'], optix.payload(rutina), qos=1, retain=True)
        if r.changed:
            self.get_logger().info(f'{r.rutina} {r.paso} {r.zona_tag()}: {r.respuesta}')
            m = MissionState()
            m.header.stamp = self.get_clock().now().to_msg()
            m.mission_id = 'celda'
            m.stage = STAGES.get(r.paso, MissionState.IDLE)
            m.stage_name = r.paso
            m.detail = r.respuesta
            self.mission_pub.publish(m)
            r.changed = False

    # ------------------------------------------------------------------ pasos (hilo)

    def start_step(self, fn, arg):
        self.token += 1
        st = Step(self.token)
        self.current = st
        threading.Thread(target=self.run_step, args=(fn, arg, st), daemon=True).start()

    def run_step(self, fn, arg, st):
        self.tls.step = st
        try:
            fn(arg)
            result = (st.token, True, '')
        except Cancelled:
            return
        except StepError as e:
            result = (st.token, False, str(e))
        except Exception as e:  # noqa: BLE001 - un error del paso no tumba el nodo
            result = (st.token, False, f'{type(e).__name__}: {e}')
        self.results.put(result)

    def cancel_step(self):
        st, self.current = self.current, None
        self.token += 1
        if st is not None:
            st.cancel.set()
            gh = st.gh
            if gh is not None:
                gh.cancel_goal_async()

    def check_cancel(self):
        if self.tls.step.cancel.is_set():
            raise Cancelled()

    def sleep(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.check_cancel()
            time.sleep(0.05)

    def wait(self, fut, timeout, what, watch=None):
        end = time.monotonic() + timeout
        while not fut.done():
            self.check_cancel()
            if watch is not None:
                watch()
            if time.monotonic() > end:
                raise StepError(f'{what}: sin respuesta en {timeout:.0f} s')
            time.sleep(0.02)
        return fut.result()

    def get_matcher(self):
        with self.lock:
            msg, m = self.map_msg, self.matcher
        if msg is None:
            return None
        if m is None:
            m = rl.MapMatcher.from_msg(msg)
            with self.lock:
                self.matcher = m
        return m

    def scan_vs_map(self, scan):
        """(pose de AMCL, puntos del escaneo en base, matcher) en el instante del escaneo;
        None si falta algo."""
        m = self.get_matcher()
        if m is None or scan is None:
            return None
        try:
            tl = self.tf.lookup_transform(self.p('base_frame'), scan.header.frame_id, Time())
            tb = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'),
                                          Time.from_msg(scan.header.stamp))
        except TransformException:
            return None
        laser = (tl.transform.translation.x, tl.transform.translation.y,
                 yaw_of(tl.transform.rotation))
        amcl = (tb.transform.translation.x, tb.transform.translation.y,
                yaw_of(tb.transform.rotation))
        pts = rl.scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                             scan.range_min, scan.range_max, laser)
        return amcl, pts, m

    def nav_watch(self):
        """Llamado ~cada 20 ms mientras Nav2 trabaja; revisa una vez por segundo."""
        now = time.monotonic()
        if now - self.watch_t < 1.0:
            return
        self.watch_t = now
        got = self.scan_vs_map(self.scan)
        if got is None:
            return
        amcl, pts, m = got
        if len(pts) < 40:
            return
        _, inl = m.cost(pts, amcl)
        if inl >= float(self.p('loc_min_coincidencia')):
            self.watch_bad_since = None
            return
        if self.watch_bad_since is None:
            self.watch_bad_since = now
            self.get_logger().warn(f'localización dudosa: solo {inl * 100:.0f} % del LiDAR '
                                   'coincide con el mapa')
        elif now - self.watch_bad_since >= float(self.p('loc_perdida_s')):
            self.watch_bad_since = None
            raise StepError(f'localización perdida: solo {inl * 100:.0f} % del LiDAR coincide '
                            f'con el mapa por {float(self.p("loc_perdida_s")):.0f} s; detengo '
                            'la navegación (relocalizar con cell_teach localizar)')

    def action(self, client, goal, what, timeout, watch=None):
        if not client.wait_for_server(timeout_sec=5.0):
            raise StepError(f'sin la acción {what}')
        gh = self.wait(client.send_goal_async(goal), 10.0, what)
        if gh is None or not gh.accepted:
            raise StepError(f'{what}: meta rechazada')
        st = self.tls.step
        st.gh = gh
        if st.cancel.is_set():                 # se canceló mientras se aceptaba
            gh.cancel_goal_async()
            raise Cancelled()
        try:
            res = self.wait(gh.get_result_async(), timeout, what, watch)
        except StepError:
            gh.cancel_goal_async()             # p. ej. el vigilante: que Nav2 se detenga
            raise
        finally:
            st.gh = None
        self.check_cancel()
        return res

    def arm_action(self, client, goal, what):
        res = self.action(client, goal, what, float(self.p('arm_timeout_s'))).result
        if not res.success:
            raise StepError(f'{what}: {res.message}')

    def named(self, pose):
        self.arm_action(self.move, MoveArm.Goal(mode=MoveArm.Goal.NAMED, named_pose=pose,
                                                velocity_scale=float(self.p('arm_speed'))),
                        f'move_arm {pose}')

    def do_nav(self, zone):
        # Sin pieza, el brazo viaja recogido dentro del robot (con pieza ya va en carry).
        if not self.p('brazo_simulado') and self.held_z is None and self.p('pose_viaje'):
            self.named(self.p('pose_viaje'))
        if self.p('nav_manual'):
            self.arrived.clear()
            self.waiting_zone = zone
            self.get_logger().warn(f'NAVEGACIÓN ASISTIDA: lleva el robot a {zone} con teleop '
                                   '(marca en el piso; la mesa a su derecha) y confirma: '
                                   'ros2 service call /optix_bridge/llegue '
                                   'std_srvs/srv/Trigger')
            end = time.monotonic() + float(self.p('nav_manual_timeout_s'))
            try:
                while not self.arrived.is_set():
                    if time.monotonic() > end:
                        raise StepError(f'nadie confirmó la llegada a {zone}')
                    self.sleep(0.1)
            finally:
                self.waiting_zone = None
            self.get_logger().info(f'llegada a {zone} confirmada')
            return
        if not self.p('navegacion_real'):
            self.sleep(float(self.p('t_sim_nav_s')))
            return
        if self.docked and zone != 'CARGA':
            res = self.action(self.undock, UndockRobot.Goal(dock_type=self.p('dock_type')),
                              'desacople', 60.0)
            if not res.result.success:
                raise StepError(f'no pude desacoplar (error {res.result.error_code})')
            self.docked = False
        if zone == 'CARGA' and self.p('carga_dock_id'):
            goal = DockRobot.Goal(use_dock_id=True, dock_id=self.p('carga_dock_id'),
                                  navigate_to_staging_pose=True)
            res = self.action(self.dock, goal, 'acople', float(self.p('nav_timeout_s')))
            if not res.result.success:
                raise StepError(f'no pude acoplar en CARGA (error {res.result.error_code})')
            self.docked = True
            return
        if zone not in self.zones:
            raise StepError(f'{zone}: sin coordenadas en zonas.yaml')
        via = [float(v) for v in self.p({'INICIO': 'via_regreso', 'UR3': 'via_ida'}.get(
            zone, 'via_regreso'))]
        if zone in ('INICIO', 'UR3') and len(via) == 2 and (via[0] or via[1])                 and zone in self.zones:
            ix, iy, _ = self.zones[zone]
            try:
                tf = self.tf.lookup_transform(self.p('map_frame'), self.p('base_frame'), Time())
                far = math.hypot(tf.transform.translation.x - ix,
                                 tf.transform.translation.y - iy) > 2.5
            except TransformException:
                far = False
            if far:
                vg = NavigateToPose.Goal()
                vg.pose.header.frame_id = self.p('map_frame')
                vyaw = math.atan2(iy - via[1], ix - via[0])
                vg.pose.pose.position.x, vg.pose.pose.position.y = via[0], via[1]
                vg.pose.pose.orientation.z = math.sin(vyaw / 2.0)
                vg.pose.pose.orientation.w = math.cos(vyaw / 2.0)
                self.get_logger().info(f'regreso por el punto intermedio ({via[0]:.2f}, '
                                       f'{via[1]:.2f})')
                self._nav_loop('punto intermedio', vg)
        x, y, yaw = self.zones[zone]
        target = self.approach_target(zone)
        if target is not None:
            # punto de espera: acerc_retiro_m más lejos de la mesa (que está a la derecha)
            off = float(self.p('acerc_retiro_m'))
            x += off * math.cos(yaw + math.pi / 2.0)
            y += off * math.sin(yaw + math.pi / 2.0)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.p('map_frame')
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info(f'Nav2 -> {zone} ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)'
                               + (' [espera; luego acercamiento con LiDAR]' if target else ''))
        self.relocalize(f'antes de ir a {zone}')
        self._nav_loop(zone, goal)
        if target is not None:
            self.lidar_approach(zone, target)

    def approach_target(self, zone):
        """Distancia (m) del centro del robot al borde de la mesa en la zona, o None si la
        zona no usa acercamiento con el LiDAR."""
        if not self.p('acercamiento_lidar'):
            return None
        val = {'INICIO': self.p('acerc_inicio_m'), 'UR3': self.p('acerc_ur3_m')}.get(zone)
        return float(val) if val and float(val) > 0.0 else None

    def scan_in_base(self, scan):
        """Puntos (x, y) del escaneo en base_footprint (TF estática del láser) o None."""
        if scan is None:
            return None
        try:
            tl = self.tf.lookup_transform(self.p('base_frame'), scan.header.frame_id, Time())
        except TransformException:
            return None
        laser = (tl.transform.translation.x, tl.transform.translation.y,
                 yaw_of(tl.transform.rotation))
        return [tuple(p) for p in rl.scan_points(scan.ranges, scan.angle_min,
                                                 scan.angle_increment, scan.range_min,
                                                 scan.range_max, laser, max_pts=720)]

    def lidar_approach(self, zone, target):
        """Se alinea paralelo al borde que ve a su derecha y se desliza hasta `target` m."""
        end = time.monotonic() + float(self.p('acerc_timeout_s'))
        stop = Twist()
        why = 'tiempo agotado'
        ang, dist = 0.0, float('nan')
        try:
            while time.monotonic() < end:
                self.check_cancel()
                pts = self.scan_in_base(self.scan)
                fit = approach.fit_edge(pts or [], y_min=-(target + 0.45), y_max=-0.12)
                if fit is None:
                    why = 'no veo el borde de la mesa a la derecha'
                    break
                ang, dist, _ = fit
                if dist < target - 0.04:
                    why = f'quedó demasiado cerca ({dist * 100:.0f} cm)'
                    break
                vy, wz, done = approach.approach_step(ang, dist, target)
                if done:
                    why = None
                    break
                cmd = Twist()
                cmd.linear.y, cmd.angular.z = vy, wz
                self.cmd_pub.publish(cmd)
                time.sleep(0.1)
        finally:
            self.cmd_pub.publish(stop)
            self.cmd_pub.publish(stop)
        if why is None:
            self.get_logger().info(f'{zone}: acercamiento con LiDAR listo: a '
                                   f'{dist * 100:.1f} cm del borde, {math.degrees(ang):+.1f}°')
        else:
            self.get_logger().warn(f'{zone}: acercamiento con LiDAR incompleto ({why}); a '
                                   f'{dist * 100:.1f} cm del borde, {math.degrees(ang):+.1f}°')
        self.sleep(0.5)
        self.relocalize(f'tras acercarme a {zone}')

    def _nav_loop(self, zone, goal):
        fails = 0
        resends = 0
        recoveries = 0
        while True:
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            self.watch_bad_since = None
            try:
                res = self.action(self.nav, goal, 'Nav2', float(self.p('nav_timeout_s')),
                                  watch=self.nav_watch if self.p('relocalizar') else None)
            except StepError as e:
                # El vigilante canceló Nav2 (AMCL perdido): ya quieto, relocalizar con la
                # ventana amplia y reenviar la meta, en vez de abortar la rutina.
                if 'localización perdida' not in str(e):
                    raise
                if recoveries >= int(self.p('recuperaciones')):
                    self.sleep(1.0)
                    try:
                        self.relocalize(f'última vez hacia {zone}')
                    except StepError:
                        raise e
                    near, dist, dyaw = self.near_zone(zone)
                    if near:
                        self.get_logger().warn(f'{zone}: me quedé a {dist * 100:.0f} cm y '
                                               f'{dyaw:+.0f}°; lo doy por llegado')
                        return
                    raise
                recoveries += 1
                self.get_logger().warn(f'{e}: me detengo, relocalizo y sigo hacia {zone} '
                                       f'({recoveries}/{int(self.p("recuperaciones"))})')
                self.sleep(1.0)
                # si sigue perdido, relocalize lanza 'localización perdida' y la rutina para;
                # si AMCL estaba bien (gente frente al LiDAR) o se corrigió, se reenvía la meta
                self.relocalize(f'recuperando hacia {zone}')
                continue
            if res.status != GoalStatus.STATUS_SUCCEEDED:
                fails += 1
                self.relocalize(f'tras fallar hacia {zone}')
                near, dist, dyaw = self.near_zone(zone)
                if near:
                    self.get_logger().warn(f'Nav2 se atoró a {dist * 100:.0f} cm y {dyaw:+.0f}° '
                                           f'de {zone}; lo doy por llegado')
                    return
                if fails > int(self.p('nav_reintentos')):
                    raise StepError(f'Nav2 no pudo llegar a {zone} (estado {res.status})')
                self.get_logger().warn(f'Nav2 no llegó a {zone} (estado {res.status}): limpio '
                                       'costmaps, relocalizo y reintento')
                self.clear_costmaps()
                continue
            fixed = self.relocalize(f'al llegar a {zone}')
            if fixed is None:
                return
            resends += 1
            if resends > int(self.p('reloc_reintentos')):
                self.get_logger().warn(f'{zone}: sigo con la corrección pendiente '
                                       f'({fixed[0] * 100:.1f} cm, {fixed[1]:+.1f}°)')
                return
            self.get_logger().info(f'{zone}: reenvío la meta con la localización corregida')

    def do_arm(self, task):
        if self.p('brazo_simulado'):
            self.sleep(float(self.p('t_sim_brazo_s')))
            return
        if task == 'RECOGER':
            self.recoger()
        else:
            self.dejar()

    def detect_piece(self):
        if not self.detect.wait_for_service(timeout_sec=5.0):
            raise StepError('sin el servicio detect_object (¿perception.launch?)')
        req = DetectObject.Request(target_class=self.p('piece_class'),
                                   min_confidence=float(self.p('min_confidence')),
                                   timeout_s=float(self.p('detect_timeout_s')))
        why = 'sin respuesta'
        for _ in range(max(1, int(self.p('detect_attempts')))):
            det = self.wait(self.detect.call_async(req),
                            float(self.p('detect_timeout_s')) + 5.0, 'detect_object')
            if det is not None and det.success:
                return det
            why = det.message if det is not None else 'sin respuesta'
            self.sleep(0.5)
        raise StepError(f'no vi la pieza: {why}')

    def mesas(self):
        return optix.table_heights(self.stations, float(self.p('mesa_inicio_z')),
                                   float(self.p('ur3_sobre_inicio')))

    def recoger(self):
        """scan -> detectar -> agarrar a la altura fija; si el agarre falla (cerró sin
        pieza, MoveIt...), otra vez desde scan, hasta pick_attempts. Un paro no se
        reintenta. Con deteccion: false (plan B), agarra en pieza_fija sin cámara."""
        tries = max(1, int(self.p('pick_attempts')))
        mesa, _ = self.mesas()
        altura = float(self.p('altura_agarre'))
        for i in range(tries):
            cam, cls = None, self.p('piece_class')
            if self.p('deteccion'):
                self.named('scan')
                self.sleep(float(self.p('scan_settle_s')))
                det = self.detect_piece()
                if det.pose.header.frame_id not in ('', self.p('base_frame')):
                    raise StepError(f'detect_object respondió en {det.pose.header.frame_id}, '
                                    f'no en {self.p("base_frame")}')
                pp = det.pose.pose.position
                cam = (pp.x, pp.y, pp.z)
                if det.detection.results:
                    cls = det.detection.results[0].hypothesis.class_id
                if mesa is None and pp.z < 0.30:
                    raise StepError(f'la pieza salió en z = {pp.z:.3f}: no agarro (sin '
                                    'mesa_z de INICIO; cell_teach mesa INICIO)')
                floor = float(self.p('mesa_camara_inicio'))
                if floor > 0.0 and pp.z < floor + float(self.p('pieza_min_sobre_mesa')):
                    # una marca plana en la mesa, no un cilindro parado: no se agarra
                    if i + 1 >= tries:
                        raise StepError(f'detección al ras de la mesa (z cámara {pp.z:.3f}, '
                                        f'mesa {floor:.3f}): parece una marca, no la pieza')
                    self.get_logger().warn(f'descarto una detección al ras de la mesa (z '
                                           f'{pp.z:.3f}); vuelvo a buscar')
                    continue
            got = optix.pick_point(cam, mesa, altura,
                                   None if self.p('deteccion') else self.p('pieza_fija'))
            if got is None:
                raise StepError('sin punto de agarre (ni cámara ni pieza_fija)')
            (x, y, z), how = got
            if cam is not None and mesa is not None and abs(cam[2] - z) > 0.05:
                self.get_logger().warn(f'la cámara puso la pieza en z = {cam[2]:.3f} y agarro '
                                       f'en {z:.3f}: ¿brazo mal calibrado?')
            self.get_logger().info(f'agarrar en ({x:.3f}, {y:.3f}, {z:.3f}) '
                                   f'{self.p("base_frame")}: {how}')
            target = PoseStamped()
            target.header.frame_id = self.p('base_frame')
            target.pose.position.x, target.pose.position.y, target.pose.position.z = x, y, z
            target.pose.orientation.w = 1.0
            try:
                self.arm_action(self.pick, PickObject.Goal(source=PickObject.Goal.FROM_POSE,
                                                           object_pose=target,
                                                           object_class=cls),
                                'pick_object')
            except StepError as e:
                if i + 1 >= tries or 'paro' in str(e):
                    raise
                self.get_logger().warn(f'{e}; reintento {i + 2}/{tries}')
                continue
            self.held_z = z
            break
        if self.p('carry') == 'tray':
            self.arm_action(self.place, PlaceObject.Goal(target=PlaceObject.Goal.TO_TRAY),
                            'place_object (bandeja)')
            self.named('stow')
        elif self.p('carry_pose'):
            self.named(self.p('carry_pose'))

    def dejar(self):
        if self.p('carry') == 'tray':
            self.arm_action(self.pick, PickObject.Goal(source=PickObject.Goal.FROM_TRAY),
                            'pick_object (bandeja)')
        if self.p('scan_antes_de_dejar'):
            self.named('scan')
        mesa_i, mesa_u = self.mesas()
        st = dict(self.stations)
        st['INICIO'] = dict(st.get('INICIO') or {}, mesa_z=mesa_i)
        st['UR3'] = dict(st.get('UR3') or {}, mesa_z=mesa_u)
        if self.p('scan_antes_de_dejar') and self.p('dejar_en_cruz'):
            self.sleep(float(self.p('scan_settle_s')))
            self.color = None
            self.sleep(0.5)                    # una imagen tomada ya quieto en scan
            cross, txt = self.find_red_cross()
            if cross is not None:
                st['UR3'] = dict(st['UR3'], dejar=cross)
                self.get_logger().info(f'dejar sobre la {txt}')
            else:
                self.get_logger().warn(f'{txt}: dejo en el punto fijo de zonas.yaml')
        (x, y, z), how = optix.place_target(st, self.held_z, self.p('drop_pose'),
                                            float(self.p('grasp_height')))
        self.get_logger().info(f'dejar en ({x:.3f}, {y:.3f}, {z:.3f}) '
                               f'{self.p("base_frame")}: {how}')
        pose = PoseStamped()
        pose.header.frame_id = self.p('base_frame')
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
        pose.pose.orientation.w = 1.0
        self.arm_action(self.place, PlaceObject.Goal(target=PlaceObject.Goal.TO_POSE,
                                                     place_pose=pose), 'place_object (UR3)')
        self.held_z = None
        self.named(self.p('pose_viaje'))

    # ------------------------------------------------------------------ cierre

    def close(self):
        self.cancel_step()
        try:
            info = self.mqtt.publish(self.topics['estado'], optix.payload({'Conectado': False}),
                                     qos=1, retain=True)
            info.wait_for_publish(timeout=1.0)
        except (RuntimeError, ValueError):
            pass
        self.mqtt.loop_stop()
        self.mqtt.disconnect()


def main():
    rclpy.init()
    node = OptixBridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
