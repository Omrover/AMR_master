"""Formato de Optix, credenciales, zonas y nivel de batería (sin ROS ni broker)."""
import json
import math
import os
import tempfile
from datetime import datetime, timezone

import pytest

from amr_cell import optix


def test_payload_roundtrip_and_tag_paths():
    t = datetime(2026, 12, 1, 9, 30, tzinfo=timezone.utc)
    text = optix.payload({'PiezaEntregada': 3, 'Respuesta': 'ok ñ'}, now=t)
    data = json.loads(text)
    assert data['Timestamp'].startswith('2026-12-01T09:30:00')
    assert data['Records'] == [{'TagName': 'PiezaEntregada', 'Value': 3},
                               {'TagName': 'Respuesta', 'Value': 'ok ñ'}]
    assert optix.read(text.encode('utf-8')) == {'PiezaEntregada': 3, 'Respuesta': 'ok ñ'}
    raw = json.dumps({'Timestamp': 'x', 'Records': [
        {'TagName': 'Model/AMR/Comando', 'Value': ' ir_a '},
        {'TagName': 'Model/AMR/Zona', 'Value': 'ur3'}, {'Value': 1}]})
    assert optix.command(optix.read(raw.encode())) == ('IR_A', 'UR3')
    assert optix.command(optix.read(b'iniciar')) == ('INICIAR', '')
    assert optix.command(optix.read(b'"DETENER"')) == ('DETENER', '')
    assert optix.command(optix.read(b'{"Records": []}')) == ('', '')


def test_topics_and_state_tags():
    assert optix.topics('amr1/') == {'comando': 'amr1/comando', 'estado': 'amr1/estado',
                                     'rutina': 'amr1/rutina', 'pieza': 'amr1/pieza_entregada'}
    assert optix.ESTADO_TAGS == ('Conectado', 'Modo', 'EnMovimiento', 'Paro', 'LocalizacionOK',
                                 'BateriaPct', 'BateriaNivel', 'X', 'Y', 'Yaw', 'ZonaActual')
    assert optix.RUTINA_TAGS == ('Rutina', 'Paso', 'Ciclos', 'Respuesta')


def test_credentials():
    d = tempfile.mkdtemp()
    path = os.path.join(d, 'optix.env')
    def write(text):
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)
        if os.name == 'posix':
            os.chmod(path, 0o600)

    base = ('# broker de la celda\nOPTIX_MQTT_HOST=192.168.3.16\nOPTIX_MQTT_PORT=1884\n'
            'OPTIX_MQTT_USER=amr1\nOPTIX_MQTT_PASS=x=y\n')
    write(base + 'AMR_ID=AMR1\n')
    assert optix.read_credentials(path) == {'host': '192.168.3.16', 'port': 1884,
                                            'user': 'amr1', 'password': 'x=y', 'amr_id': 'amr1'}
    if os.name == 'posix':
        os.chmod(path, 0o644)
        with pytest.raises(RuntimeError):
            optix.read_credentials(path)                     # legible por otros
    write(base)
    assert optix.read_credentials(path)['amr_id'] == ''      # sin AMR_ID: vale
    write(base + 'AMR_ID=amr2\n')
    with pytest.raises(RuntimeError):
        optix.read_credentials(path)                         # usuario de otro AMR
    write(base.replace('amr1', 'amr/#') + 'AMR_ID=amr/#\n')
    with pytest.raises(RuntimeError):
        optix.read_credentials(path)                         # comodines en el tópico
    write('OPTIX_MQTT_HOST=h\n')
    with pytest.raises(RuntimeError):
        optix.read_credentials(path)
    with pytest.raises(RuntimeError):
        optix.read_credentials(os.path.join(d, 'no_existe.env'))


def test_battery_level():
    assert optix.battery_level(24.5, 21.0, 19.8) == 'OK'
    assert optix.battery_level(20.5, 21.0, 19.8) == 'BAJA'
    assert optix.battery_level(19.8, 21.0, 19.8) == 'CRITICA'
    assert optix.battery_level(float('nan'), 21.0, 19.8) == 'SIN_DATO'
    assert optix.battery_level(None, 21.0, 19.8) == 'SIN_DATO'


def test_zones():
    pytest.importorskip('yaml')
    d = tempfile.mkdtemp()
    path = os.path.join(d, 'zonas.yaml')
    with open(path, 'w', encoding='utf-8') as f:
        f.write('zonas:\n  inicio: {x: 1.0, y: 2.0, yaw_deg: 90}\n'
                '  UR3: {x: null, y: 0, yaw_deg: 0}\n  CARGA: {x: -1.5, y: 0.0, yaw_deg: 180}\n')
    z = optix.read_zones(path)
    assert set(z) == {'INICIO', 'CARGA'}
    assert z['INICIO'][:2] == (1.0, 2.0) and math.isclose(z['INICIO'][2], math.pi / 2)
    assert optix.read_zones(os.path.join(d, 'nada.yaml')) == {}


def test_brief_mcu_fault_is_filtered():
    f = optix.Sostenida()
    assert f.update(False, 0.0, 1.5) is False
    assert f.update(True, 10.0, 1.5) is False        # empieza la falla
    assert f.update(True, 10.5, 1.5) is False
    assert f.update(False, 10.8, 1.5) is False       # la RoboClaw volvió: no detiene
    assert f.update(True, 20.0, 1.5) is False        # otra falla, cuenta desde cero
    assert f.update(True, 21.0, 1.5) is False
    assert f.update(True, 21.5, 1.5) is True         # 1.5 s seguida: ahora sí detiene
    assert abs(f.age(21.5) - 1.5) < 1e-9
    assert f.update(True, 22.0, 0.0) is True         # tolerancia 0: como antes
