"""Protocolo MQTT de la celda con FactoryTalk Optix (sin ROS ni paho: se prueba solo).

Formato fijo de Optix en los tres tópicos:
    {"Timestamp": "<ISO 8601>", "Records": [{"TagName": "...", "Value": ...}, ...]}

    <prefijo>/comando           Optix -> AMR   tags Comando (+ Zona en IR_A)
    <prefijo>/estado            AMR -> Optix   cada 0.5 s, retenido; LWT {Conectado: false}
    <prefijo>/pieza_entregada   AMR -> Optix   tag PiezaEntregada = número de ciclo

Contrato completo: CELL_CONTRACT.md.
"""
import json
import math
import os
import stat
from datetime import datetime, timezone

COMMANDS = ('INICIAR', 'DETENER', 'ARMAR', 'IR_A', 'PIEZA_LISTA', 'MESA_LIBRE', 'ESTADO')
ZONES = ('INICIO', 'UR3', 'CARGA')
MAX_PAYLOAD = 4096

# Tags que publica el AMR en <prefijo>/estado, en este orden (los espera Optix).
STATE_TAGS = ('Conectado', 'Modo', 'EnMovimiento', 'Paro', 'LocalizacionOK', 'BateriaPct',
              'BateriaNivel', 'X', 'Y', 'Yaw', 'ZonaActual', 'Rutina', 'Paso', 'Ciclos',
              'Respuesta')


def topics(prefix='amr'):
    prefix = prefix.rstrip('/')
    return {'comando': f'{prefix}/comando', 'estado': f'{prefix}/estado',
            'pieza': f'{prefix}/pieza_entregada'}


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
    """Archivo KEY=VALUE con OPTIX_MQTT_HOST/PORT/USER/PASS -> (host, port, user, pass).

    En Linux exige permisos 600: tiene la contraseña del broker de la celda.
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
    return (values['OPTIX_MQTT_HOST'], int(values['OPTIX_MQTT_PORT']),
            values['OPTIX_MQTT_USER'], values['OPTIX_MQTT_PASS'])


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
