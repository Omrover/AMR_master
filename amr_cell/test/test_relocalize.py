"""Relocalización con el LiDAR contra el mapa (sin ROS)."""
import math

import numpy as np
import pytest

from amr_cell import relocalize as rl

pytest.importorskip('numpy')


def room():
    """Cuarto de 6 x 4 m (res 5 cm, origen en -1, -1) con dos cajas, como el de la celda."""
    res, ox, oy = 0.05, -1.0, -1.0
    g = np.zeros((80, 120), dtype=np.int16)
    g[0, :] = g[-1, :] = 100
    g[:, 0] = g[:, -1] = 100
    g[12:20, 30:60] = 100            # caja (fila 12 = y -0.4)
    g[50:70, 80:90] = 100            # otra
    g[30:33, 10:14] = 100            # una pata
    return g, res, (ox, oy)


def fake_scan(g, res, origin, pose, max_r=4.0):
    """Un LiDAR de 1°: cada rayo avanza de 1 cm hasta la primera celda ocupada (pega en la
    cara del obstáculo, como el de verdad). Puntos en el marco del robot."""
    x, y, yaw = pose
    pts = []
    for k in range(360):
        a = math.radians(k)
        ca, sa = math.cos(yaw + a), math.sin(yaw + a)
        for i in range(1, int(max_r / 0.01)):
            r = i * 0.01
            col = int(math.floor((x + r * ca - origin[0]) / res))
            row = int(math.floor((y + r * sa - origin[1]) / res))
            if not (0 <= row < g.shape[0] and 0 <= col < g.shape[1]):
                break
            if g[row, col] >= 65:
                pts.append((r * math.cos(a), r * math.sin(a)))
                break
    return np.array(pts)


def test_recovers_a_rotated_and_shifted_amcl_pose():
    g, res, o = room()
    m = rl.MapMatcher(g, res, o)
    true = (1.17, 0.05, math.radians(-2.0))
    pts = fake_scan(g, res, o, true)
    prior = (1.17 - 0.12, 0.05 + 0.10, math.radians(5.0))      # AMCL: 15 cm y 7° de error
    r = m.match(pts, prior)
    x, y, yaw = r['pose']
    assert abs(x - true[0]) < 0.02 and abs(y - true[1]) < 0.02
    assert abs(math.degrees(yaw - true[2])) < 0.6
    assert r['inliers'] > 0.9 and r['prior_inliers'] < 0.5
    ok, why = rl.verdict(r)
    assert ok, why
    dx, dy, d, dyaw = rl.correction(prior, r['pose'])
    assert abs(d - math.hypot(0.12, 0.10)) < 0.03 and abs(dyaw + 7.0) < 0.7


def test_rejects_when_lost_or_map_changed():
    g, res, o = room()
    m = rl.MapMatcher(g, res, o)
    true = (1.17, 0.05, 0.0)
    pts = fake_scan(g, res, o, true)
    far = m.match(pts, (true[0] + 0.6, true[1], 0.0), xy_win=0.3)
    ok, why = rl.verdict(far)
    assert not ok
    rng = np.random.default_rng(1)                       # escaneo que no se parece al mapa
    junk = rng.uniform(-2, 2, size=(200, 2))
    ok, why = rl.verdict(m.match(junk, true))
    assert not ok and ('coincide' in why or 'borde' in why or 'mejora' in why)
    assert not rl.verdict(far)[0]                         # mínimo falso de pasillo (~75 %)


def test_scan_points_to_base_frame():
    pts = rl.scan_points([1.0, float('inf'), 2.0, 0.05], -math.pi / 2, math.pi / 2, 0.1, 12.0,
                         (0.2, 0.0, math.pi))
    # láser girado 180° y 0.2 m adelante: su derecha (-90°) es +y del robot, su izquierda -y
    assert pts.shape == (2, 2)
    assert np.allclose(pts[0], [0.2, 1.0], atol=1e-9)
    assert np.allclose(pts[1], [0.2, -2.0], atol=1e-9)


def test_good_amcl_pose_is_kept_with_any_window():
    """Con ventana 0.25 (no múltiplo del paso) la rejilla vieja no pasaba por la pose de
    AMCL y un AMCL ya correcto salía como 'no mejora'."""
    g, res, o = room()
    m = rl.MapMatcher(g, res, o)
    true = (1.17, 0.05, math.radians(-2.0))
    pts = fake_scan(g, res, o, true)
    r = m.match(pts, true, xy_win=0.25, yaw_win_deg=10.0)
    ok, why = rl.verdict(r)
    assert ok, why
    _, _, d, dyaw = rl.correction(true, r['pose'])
    assert d < 0.015 and abs(dyaw) < 0.5
