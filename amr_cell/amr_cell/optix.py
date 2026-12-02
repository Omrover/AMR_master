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


def read_zones(path):
    """zonas.yaml -> {ZONA: (x, y, yaw_rad)} en el frame map; las zonas con null se omiten."""
    path = os.path.expanduser(path)
    if not os.path.isfile(path):
        return {}
    import yaml
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    zones = {}
    for name, z in (data.get('zonas') or {}).items():
        try:
            zones[str(name).upper()] = (float(z['x']), float(z['y']),
                                        math.radians(float(z['yaw_deg'])))
        except (TypeError, KeyError, ValueError):
            continue
    return zones


def battery_level(volt, low_v, critical_v):
    """Tensión de la LiPo -> 'OK', 'BAJA', 'CRITICA' o 'SIN_DATO'."""
    if volt is None or not math.isfinite(volt) or volt <= 0.0:
        return 'SIN_DATO'
    if volt <= critical_v:
        return 'CRITICA'
    if volt <= low_v:
        return 'BAJA'
    return 'OK'
