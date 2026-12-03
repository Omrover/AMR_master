"""Protocolo MQTT de la celda con FactoryTalk Optix (sin ROS ni paho: se prueba solo).

Formato fijo de Optix en todos los tópicos:
    {"Timestamp": "<ISO 8601>", "Records": [{"TagName": "...", "Value": ...}, ...]}

El prefijo es el AMR_ID que asigna la celda (amr1, amr2; amr es el del primer AMR):
    <prefijo>/comando           Optix -> AMR   tags Comando (+ Zona en IR_A)
    <prefijo>/estado            AMR -> Optix   ESTADO_TAGS cada 0.5 s; LWT {Conectado: false}
    <prefijo>/rutina            AMR -> Optix   RUTINA_TAGS cada 0.5 s y en cada cambio
    <prefijo>/pieza_entregada   AMR -> Optix   tag PiezaEntregada = número de ciclo

Contrato completo: CELL_CONTRACT.md.
"""
import json
import math
import os
import re
import stat
from datetime import datetime, timezone

COMMANDS = ('INICIAR', 'DETENER', 'ARMAR', 'IR_A', 'PIEZA_LISTA', 'MESA_LIBRE', 'ESTADO')
ZONES = ('INICIO', 'UR3', 'CARGA')
MAX_PAYLOAD = 4096

# Tags de cada tópico, en el orden de la guía de la celda.
ESTADO_TAGS = ('Conectado', 'Modo', 'EnMovimiento', 'Paro', 'LocalizacionOK', 'BateriaPct',
               'BateriaNivel', 'X', 'Y', 'Yaw', 'ZonaActual')
RUTINA_TAGS = ('Rutina', 'Paso', 'Ciclos', 'Respuesta')
AMR_ID_RE = re.compile(r'[a-z][a-z0-9_]*')


def topics(prefix='amr'):
    prefix = prefix.rstrip('/')
    return {'comando': f'{prefix}/comando', 'estado': f'{prefix}/estado',
            'rutina': f'{prefix}/rutina', 'pieza': f'{prefix}/pieza_entregada'}


def payload(tags, now=None):
    """{TagName: Value} -> JSON de Optix (Timestamp ISO con zona horaria local)."""
    now = now or datetime.now(timezone.utc).astimezone()
    return json.dumps({'Timestamp': now.isoformat(),
                       'Records': [{'TagName': k, 'Value': v} for k, v in tags.items()]},
                      ensure_ascii=False)


def read(raw):
    """JSON de Optix -> {nombre_corto: valor}. Texto plano = un Comando.

    Optix puede mandar el TagName con ruta ("Model/AMR/Comando"): se queda el
    último tramo.
    """
    text = raw.decode('utf-8', errors='replace').strip() if isinstance(raw, bytes) else str(raw)
    try:
        data = json.loads(text)
    except json.JSONDecodeError:
        return {'Comando': text} if text else {}
    tags = {}
    if isinstance(data, dict):
        for r in data.get('Records', []):
            if isinstance(r, dict) and 'TagName' in r:
                tags[str(r.get('TagName', '')).split('/')[-1]] = r.get('Value')
    elif isinstance(data, str):
        tags['Comando'] = data
    return tags


def truthy(x):
    """Valor de un tag booleano de Optix (bool, número o texto)."""
    if isinstance(x, str):
        return x.strip().lower() in ('true', '1', 'si', 'sí', 'yes', 'on')
    return bool(x)


def command(tags):
    """(COMANDO, ZONA) en mayúsculas; ('', '') si el mensaje no trae comando."""
    cmd = str(tags.get('Comando', '') or '').strip().upper()
    zone = str(tags.get('Zona', '') or '').strip().upper()
    return cmd, zone


def read_credentials(path):
    """Archivo KEY=VALUE (OPTIX_MQTT_HOST/PORT/USER/PASS y AMR_ID) -> dict
    host, port, user, password, amr_id ('' si no viene).

    En Linux exige permisos 600: tiene la contraseña del broker de la celda. Si viene
    AMR_ID, tiene que coincidir con el usuario (amr1 con amr1): así un AMR no publica
    en los tópicos de otro por un archivo copiado.
    """
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        raise RuntimeError(f'No existe {path}: crea el archivo de credenciales de Optix '
                           '(ver CELL_CONTRACT.md)')
    if os.name == 'posix':
        mode = stat.S_IMODE(os.stat(path).st_mode)
        if mode & 0o077:
            raise RuntimeError(f'{path} debe tener permisos 600 (ahora {oct(mode)}): '
                               f'chmod 600 {path}')
    values = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith('#') and '=' in line:
                k, v = line.split('=', 1)
                values[k.strip()] = v.strip()
    missing = [k for k in ('OPTIX_MQTT_HOST', 'OPTIX_MQTT_PORT', 'OPTIX_MQTT_USER',
                           'OPTIX_MQTT_PASS') if not values.get(k)]
    if missing:
        raise RuntimeError(f'Faltan en {path}: {", ".join(missing)}')
    amr_id = values.get('AMR_ID', '').strip().lower()
    if amr_id:
        if not AMR_ID_RE.fullmatch(amr_id):
            raise RuntimeError(f'AMR_ID inválido en {path}: "{amr_id}" (p. ej. amr1)')
        if values['OPTIX_MQTT_USER'] != amr_id:
            raise RuntimeError(f'En {path} el usuario ({values["OPTIX_MQTT_USER"]}) y el '
                               f'AMR_ID ({amr_id}) deben coincidir')
    return {'host': values['OPTIX_MQTT_HOST'], 'port': int(values['OPTIX_MQTT_PORT']),
            'user': values['OPTIX_MQTT_USER'], 'password': values['OPTIX_MQTT_PASS'],
            'amr_id': amr_id}


ZONES_HEADER = """\
# Posiciones fijas de la celda (las escribe `ros2 run amr_cell cell_teach`; se pueden
# editar a mano). Por zona:
#   x, y, yaw_deg  pose del robot en el frame map (Nav2 la usa como meta)
#   mesa_z         altura de la mesa frente al robot, en base_footprint, medida con la
#                  cámara (el mismo marco que el brazo; no con cinta)
#   dejar          [x, y] en base_footprint donde se deja la pieza (UR3)
"""


def _num(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return f if math.isfinite(f) else None


def _load_yaml(path):
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        return {}
    import yaml
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def read_stations(path):
    """zonas.yaml -> {ZONA: {'pose': (x, y, yaw_rad) | None, 'mesa_z': m | None,
    'dejar': (x, y) | None}}. Lo que falte o esté en null queda en None."""
    out = {}
    for name, z in (_load_yaml(path).get('zonas') or {}).items():
        z = z if isinstance(z, dict) else {}
        x, y, yaw = _num(z.get('x')), _num(z.get('y')), _num(z.get('yaw_deg'))
        drop = z.get('dejar')
        drop = (_num(drop[0]), _num(drop[1])) if isinstance(drop, (list, tuple)) \
            and len(drop) >= 2 else (None, None)
        out[str(name).upper()] = {
            'pose': (x, y, math.radians(yaw)) if None not in (x, y, yaw) else None,
            'mesa_z': _num(z.get('mesa_z')),
            'dejar': drop if None not in drop else None,
        }
    return out


def read_zones(path):
    """zonas.yaml -> {ZONA: (x, y, yaw_rad)} en el frame map; las zonas sin pose se omiten."""
    return {n: s['pose'] for n, s in read_stations(path).items() if s['pose'] is not None}


def write_station(path, name, **fields):
    """Actualiza (o crea) la zona `name` de zonas.yaml con fields (x, y, yaw_deg, mesa_z,
    dejar) sin tocar las demás. Escritura atómica; devuelve la zona como quedó."""
    import yaml
    path = os.path.expanduser(path)
    data = _load_yaml(path)
    zones = data.get('zonas') or {}
    for z in ZONES:
        zones.setdefault(z, {'x': None, 'y': None, 'yaw_deg': None})
    zone = dict(zones.get(name.upper()) or {})
    for k, v in fields.items():
        zone[k] = [round(float(a), 3) for a in v] if isinstance(v, (list, tuple)) \
            else (round(float(v), 3) if v is not None else None)
    zones[name.upper()] = zone
    data['zonas'] = zones
    folder = os.path.dirname(path) or '.'
    os.makedirs(folder, exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(ZONES_HEADER)
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True, default_flow_style=None)
    os.replace(tmp, path)
    return zone


def table_heights(stations, inicio_z=0.0, ur3_over_inicio=0.0):
    """(mesa de INICIO, mesa del UR3) en base_footprint, o None si no se sabe.

    INICIO: inicio_z si es > 0 (fijo), si no `mesa_z` de INICIO en zonas.yaml.
    UR3: INICIO + ur3_over_inicio si es > 0 (la diferencia medida con cinta: solo hace falta
    conocer una mesa), si no `mesa_z` de UR3 en zonas.yaml."""
    ini = float(inicio_z) if inicio_z and inicio_z > 0.0 \
        else (stations.get('INICIO') or {}).get('mesa_z')
    if ur3_over_inicio and ur3_over_inicio > 0.0:
        ur3 = ini + float(ur3_over_inicio) if ini is not None else None
    else:
        ur3 = (stations.get('UR3') or {}).get('mesa_z')
    return ini, ur3


def pick_point(cam_xyz, mesa_inicio, altura, fixed_xy=None):
    """Punto de agarre en base_footprint -> ((x, y, z), explicación) o None.

    x, y: los de la cámara, o fixed_xy (plan B sin detección). z: mesa de INICIO + altura
    (la pieza siempre está parada en esa mesa: no depende de la calibración de la cámara);
    sin mesa conocida, la z de la cámara."""
    if fixed_xy is not None:
        x, y = float(fixed_xy[0]), float(fixed_xy[1])
        src = 'posición fija'
    elif cam_xyz is not None:
        x, y = float(cam_xyz[0]), float(cam_xyz[1])
        src = 'cámara'
    else:
        return None
    if mesa_inicio is not None:
        return (x, y, mesa_inicio + float(altura)), \
            f'x, y de {src}; z = mesa {mesa_inicio:.3f} + {float(altura) * 100:.1f} cm'
    if cam_xyz is None:
        return None
    return (x, y, float(cam_xyz[2])), f'x, y, z de {src} (sin mesa de INICIO)'


def place_target(stations, held_z, drop_pose, grasp_height):
    """Dónde dejar la pieza al llegar a UR3, en base_footprint -> ((x, y, z), explicación).

    x, y: `dejar` de UR3 en zonas.yaml, si no drop_pose. z: con mesa_z de UR3 medida,
    mesa + altura a la que el gripper sostiene la pieza sobre su base. Esa altura sale
    del agarre en INICIO (held_z - mesa_z de INICIO) si las dos están; si no, grasp_height.
    Sin mesa_z de UR3, la z de drop_pose."""
    ur3 = stations.get('UR3') or {}
    x, y = ur3['dejar'] if ur3.get('dejar') else (float(drop_pose[0]), float(drop_pose[1]))
    mesa = ur3.get('mesa_z')
    if mesa is None:
        return (x, y, float(drop_pose[2])), 'drop_pose (sin mesa_z de UR3 en zonas.yaml)'
    ini = (stations.get('INICIO') or {}).get('mesa_z')
    if held_z is not None and ini is not None and 0.0 < held_z - ini < 0.3:
        h = held_z - ini
        how = f'mesa UR3 {mesa:.3f} + {h * 100:.1f} cm (altura del agarre en INICIO)'
    else:
        h = float(grasp_height)
        how = f'mesa UR3 {mesa:.3f} + grasp_height {h * 100:.1f} cm'
    return (x, y, mesa + h), how


class Sostenida:
    """Filtro de fallas breves: update() da True solo cuando la condición lleva al menos
    `grace` s seguida. Ej.: la RoboClaw 128 deja de contestar ~0.3 s al arrancar los
    motores (caída de tensión) y el MCU la marca en falla; se recupera sola."""

    def __init__(self):
        self.since = None

    def update(self, active, now, grace):
        if not active:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= float(grace)

    def age(self, now):
        return 0.0 if self.since is None else now - self.since


def battery_level(volt, low_v, critical_v):
    """Tensión de la LiPo -> 'OK', 'BAJA', 'CRITICA' o 'SIN_DATO'."""
    if volt is None or not math.isfinite(volt) or volt <= 0.0:
        return 'SIN_DATO'
    if volt <= critical_v:
        return 'CRITICA'
    if volt <= low_v:
        return 'BAJA'
    return 'OK'
