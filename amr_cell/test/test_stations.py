import math
import os
import tempfile

import numpy as np
import pytest

from amr_cell import optix
from amr_cell.teach import edge_height, surface_height


def test_place_target_without_and_with_teach():
    xyz, how = optix.place_target({}, None, [0.5, 0.0, 0.55], 0.045)
    assert xyz == (0.5, 0.0, 0.55) and 'drop_pose' in how
    st = {'UR3': {'pose': None, 'mesa_z': 0.62, 'dejar': (0.48, 0.02)}}
    xyz, how = optix.place_target(st, None, [0.5, 0.0, 0.55], 0.045)
    assert xyz[:2] == (0.48, 0.02) and abs(xyz[2] - 0.665) < 1e-9 and 'grasp_height' in how
    st['INICIO'] = {'pose': None, 'mesa_z': 0.636, 'dejar': None}
    xyz, how = optix.place_target(st, 0.681, [0.5, 0.0, 0.55], 0.045)   # agarró 4.5 cm arriba
    assert abs(xyz[2] - (0.62 + 0.045)) < 1e-9 and 'INICIO' in how
    xyz, _ = optix.place_target(st, 0.20, [0.5, 0.0, 0.55], 0.045)      # agarre absurdo
    assert abs(xyz[2] - 0.665) < 1e-9


def test_write_and_read_stations():
    pytest.importorskip('yaml')
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'maps', 'zonas.yaml')
        optix.write_station(path, 'inicio', x=1.23456, y=-0.5, yaw_deg=90.0)
        optix.write_station(path, 'UR3', mesa_z=0.6204, dejar=[0.5, 0.0])
        optix.write_station(path, 'INICIO', mesa_z=0.636)
        st = optix.read_stations(path)
        pose = st['INICIO']['pose']
        assert pose[0] == 1.235 and abs(pose[2] - math.pi / 2) < 1e-9
        assert st['INICIO']['mesa_z'] == 0.636
        assert st['UR3']['pose'] is None and st['UR3']['dejar'] == (0.5, 0.0)
        assert st['UR3']['mesa_z'] == 0.62
        assert st['CARGA']['pose'] is None
        assert optix.read_zones(path) == {'INICIO': st['INICIO']['pose']}
        assert open(path, encoding='utf-8').read().startswith('# Posiciones fijas')


def _down_camera(z_cam=0.80):
    c = s = math.sqrt(0.5)                   # mira 45° hacia abajo, hacia +x
    zc, xc = np.array([c, 0.0, -s]), np.array([0.0, -1.0, 0.0])
    t = np.eye(4)
    t[:3, :3] = np.column_stack([xc, np.cross(zc, xc), zc])
    t[:3, 3] = [0.30, 0.0, z_cam]
    return t


def test_surface_height_from_synthetic_depth():
    t = _down_camera()
    k = np.array([[200.0, 0, 160], [0, 200.0, 120], [0, 0, 1]])
    depth = np.zeros((240, 320))
    r = t[:3, :3]
    for v in range(240):
        for u in range(320):
            dw = r @ np.array([(u - 160) / 200.0, (v - 120) / 200.0, 1.0])
            if dw[2] < -1e-6:
                depth[v, u] = (0.62 - t[2, 3]) / dw[2]        # mesa a 0.62 m
    res = surface_height(depth, k, t, (0.50, 0.0), radius=0.05, step=1)
    assert res is not None
    z, n, spread = res
    assert abs(z - 0.62) < 1e-6 and n > 100 and spread < 1e-6
    assert surface_height(depth, k, t, (3.0, 0.0), radius=0.05) is None   # fuera de la vista


def test_edge_height_of_a_table_seen_grazing():
    """Cámara a 0.75 m mirando 16° abajo; mesa a 0.68 con canto en x = 0.43: la cubierta
    no da profundidad (rasante) y solo se ve la cara vertical."""
    a = math.radians(16.0)
    zc = np.array([math.cos(a), 0.0, -math.sin(a)])
    xc = np.array([0.0, -1.0, 0.0])
    t = np.eye(4)
    t[:3, :3] = np.column_stack([xc, np.cross(zc, xc), zc])
    t[:3, 3] = [0.275, 0.0, 0.75]
    k = np.array([[200.0, 0, 160], [0, 200.0, 120], [0, 0, 1]])
    depth = np.zeros((240, 320))
    for v in range(240):
        for u in range(320):
            dw = t[:3, :3] @ np.array([(u - 160) / 200.0, (v - 120) / 200.0, 1.0])
            if dw[0] <= 1e-6:
                continue
            s = (0.43 - 0.275) / dw[0]               # cara vertical en x = 0.43
            z = 0.75 + s * dw[2]
            if 0.60 <= z <= 0.68:
                depth[v, u] = s                      # profundidad óptica (z de la cámara)
    res = edge_height(depth, k, t, step=1)
    assert res is not None
    z, n, x_edge, tall = res
    assert abs(x_edge - 0.43) < 0.005 and abs(z - 0.68) < 0.005 and tall > 0.05
    assert surface_height(depth, k, t, (0.50, 0.0), radius=0.05, step=1) is None


def test_fixed_heights_for_the_final_test():
    st = {'INICIO': {'pose': None, 'mesa_z': 0.60, 'dejar': None},
          'UR3': {'pose': None, 'mesa_z': 0.70, 'dejar': (0.64, 0.0)}}
    assert optix.table_heights(st) == (0.60, 0.70)
    ini, ur3 = optix.table_heights(st, 0.572, 0.058)        # fija + diferencia de cinta
    assert ini == 0.572 and abs(ur3 - 0.630) < 1e-9
    ini, ur3 = optix.table_heights(st, 0.0, 0.058)          # INICIO de zonas.yaml
    assert ini == 0.60 and abs(ur3 - 0.658) < 1e-9
    assert optix.table_heights({}, 0.0, 0.058) == (None, None)
    # agarre: z de la mesa, no de la cámara (la cámara dice 0.55: calibración chueca)
    (x, y, z), how = optix.pick_point((0.61, 0.02, 0.55), 0.572, 0.035)
    assert (x, y) == (0.61, 0.02) and abs(z - 0.607) < 1e-9 and 'mesa' in how
    (x, y, z), _ = optix.pick_point(None, 0.572, 0.035, fixed_xy=[0.62, 0.0])
    assert (x, y) == (0.62, 0.0) and abs(z - 0.607) < 1e-9
    assert optix.pick_point((0.6, 0.0, 0.66), None, 0.035)[0] == (0.6, 0.0, 0.66)
    assert optix.pick_point(None, None, 0.035) is None
    # dejar: mesa del UR3 + la misma altura del agarre
    st2 = {'INICIO': {'mesa_z': 0.572}, 'UR3': {'mesa_z': 0.630, 'dejar': (0.64, 0.0)}}
    (x, y, z), _ = optix.place_target(st2, 0.607, [0.5, 0.0, 0.55], 0.045)
    assert (x, y) == (0.64, 0.0) and abs(z - 0.665) < 1e-9
