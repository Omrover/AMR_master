"""Reglas de cell_monitor (sin ROS, se prueban solas): qué mensajes van a la terminal,
cómo se leen las fallas del MCU y qué pista dar para cada error conocido."""
import math

# Bits de /llc/status.faults (AMR_LLC/protocol/CONTRACT.md).
FAULT_BITS = ((1, 'RoboClaw 128'), (2, 'RoboClaw 129'), (4, 'IMU'), (8, 'CAN del brazo'),
              (16, 'motor del brazo'), (32, 'gripper'), (64, 'batería crítica'),
              (128, 'botón de paro'))

# Mensajes de /rosout que el monitor ya cuenta por su lado (o que solo hacen ruido).
QUIET = ('fallas MCU', 'Parameter controller_server.verbose', 'planner_id',
         'Execution of motions should always start', 'planning volume was not specified',
         'Ignoring the state supplied')

# (texto en el mensaje, pista)
HINTS = (
    ('brazo sin calibrar', 'brazo en rest (apoyado en su tope) y: '
                           'ros2 service call /arm/calibrate std_srvs/srv/Trigger'),
    ('MCU offline', 'la Tlaloc se reinició o perdió la red: revisar alimentación; '
                    'después, calibrar el brazo'),
    ('detect_object', '¿corre la NCS1? ros2 run amr_perception ncs_server_docker '
                      '--model ~/amr_models/piezas.xml'),
    ('no vi la pieza', 'mirar /detector/debug_image y /object_localizer/debug_image'),
    ('sin coordenadas', 'enseñar la zona: ros2 run amr_cell cell_teach zona <ZONA>'),
    ('paro de emergencia', 'liberar: ros2 service call /llc/set_estop std_srvs/srv/SetBool '
                           '"{data: false}"'),
    ('Failed to transform initial pose', 'dar otra vez la 2D Pose Estimate en RViz'),
    ('el MCU detuvo el brazo', 'paro breve o reinicio del MCU: revisar /llc/status'),
)

LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}


def decode_faults(mask):
    """Bitmask de fallas del MCU -> nombres."""
    return [name for bit, name in FAULT_BITS if mask & bit]


def hint_for(msg):
    for key, hint in HINTS:
        if key in msg:
            return hint
    return None


def battery_level(volt, low_v=21.0, critical_v=19.8):
    if volt is None or not math.isfinite(volt) or volt <= 0.0:
        return 'SIN_DATO'
    if volt <= critical_v:
        return 'CRITICA'
    return 'BAJA' if volt <= low_v else 'OK'


class Dedup(object):
    """¿Ya se mostró esta clave hace menos de `window` s?"""

    def __init__(self, window=15.0):
        self.window = window
        self.last = {}

    def fresh(self, key, now):
        t = self.last.get(key)
        if t is not None and now - t < self.window:
            return False
        self.last[key] = now
        return True


def rosout_wanted(name, level, msg):
    """¿Va a la terminal este mensaje de /rosout? WARN o más de cualquiera (salvo QUIET);
    INFO de optix_bridge, y las metas de bt_navigator."""
    if any(q in msg for q in QUIET):
        return False
    if level >= 30:
        return True
    if level >= 20 and name == 'optix_bridge':
        return True
    return level >= 20 and name == 'bt_navigator' and (
        'Begin navigating' in msg or 'Goal succeeded' in msg or 'Goal failed' in msg
        or 'aborted' in msg)
