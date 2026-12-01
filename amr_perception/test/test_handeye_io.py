"""Resultado y archivo de muestras del hand-eye: tipos de YAML y cálculo offline."""
import math
import os
import tempfile

import numpy as np
import pytest

from amr_perception import geometry as g
from amr_perception import handeye_io as hio

yaml = pytest.importorskip('yaml')
pytest.importorskip('cv2')


def make(n=12, seed=4):
    """Brazo de 4 GDL con la cámara montada; la URDF tiene el soporte 37 mm y 3° mal."""
    rng = np.random.default_rng(seed)
    t_mount_opt = g.make_t(g.matrix_from_rpy(-math.pi / 2, 0, -math.pi / 2), [0, 0.012, 0])
    t_hand_mount = g.make_t(g.matrix_from_rpy(0.34, -1.5, 0.02), [-0.10, 0.04, 0.001])
    x = t_hand_mount @ t_mount_opt                              # mano -> óptico
    board = g.make_t(g.matrix_from_rpy(0.0, 0.3, 0.1), [0.6, 0.05, 0.4])
    samples = []
    for _ in range(n):
        a = g.make_t(g.matrix_from_rpy(0.0, rng.uniform(-0.5, 0.5), rng.uniform(-0.4, 0.4)),
                     [0.3 + rng.uniform(-0.05, 0.05), rng.uniform(-0.1, 0.1), 0.6])
        samples.append((a, g.inv_t(a @ x) @ board, 20, 0.3))
    urdf = t_hand_mount @ g.make_t(g.matrix_from_rpy(0, 0.05, 0), [0.02, -0.01, 0.03])
    return samples, t_mount_opt, t_hand_mount, urdf


def test_report_is_plain_yaml_and_recovers_the_mount():
    samples, t_mount_opt, truth, urdf = make()
    out, msg = hio.solve_report(samples, t_mount_opt, urdf)
    back = yaml.safe_load(yaml.safe_dump(out))      # con numpy.float64 esto truena
    xyz = np.array([float(v) for v in back['camera_mount_xyz'].split()])
    rpy = [float(v) for v in back['camera_mount_rpy'].split()]
    assert np.allclose(xyz, truth[:3, 3], atol=2e-5)
    assert g.rotation_angle(g.matrix_from_rpy(*rpy) @ truth[:3, :3].T) < 5e-4
    assert back['board_still_rms_mm'] < 0.1 and back['samples'] == 12
    change = 1000 * math.sqrt(0.02**2 + 0.01**2 + 0.03**2)
    assert back['change_vs_urdf_mm'] == pytest.approx(change, abs=0.2)
    assert back['camera_mount_xyz'] in msg


def test_samples_file_roundtrip_and_offline_solve():
    samples, t_mount_opt, truth, urdf = make()
    path = os.path.join(tempfile.mkdtemp(), 'muestras.yaml')
    hio.write_yaml(path, hio.samples_doc(samples, t_mount_opt, urdf, {'hand_frame': 'l4'}))
    assert not os.path.exists(path + '.tmp')
    loaded, tmo, tum = hio.load_samples(path)
    assert len(loaded) == 12 and np.allclose(loaded[3][0], samples[3][0], atol=1e-6)
    out, _ = hio.solve_report(loaded, tmo, tum)
    xyz = np.array([float(v) for v in out['camera_mount_xyz'].split()])
    assert np.allclose(xyz, truth[:3, 3], atol=1e-4)


def test_failures_raise_value_error():
    samples, t_mount_opt, _, urdf = make()
    with pytest.raises(ValueError):
        hio.solve_report(samples[:4], t_mount_opt, urdf)
    with pytest.raises(ValueError):
        hio.solve_report(samples, None, urdf)
