import math

import numpy as np
import pytest

from amr_perception import geometry as g


def random_t(rng, ang=0.6, pos=0.3):
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    a = rng.uniform(-ang, ang)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    r = np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k
    return g.make_t(r, rng.uniform(-pos, pos, size=3))


def test_quaternion_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(50):
        r = random_t(rng, ang=3.0)[:3, :3]
        assert np.allclose(g.quat_to_matrix(*g.matrix_to_quat(r)), r, atol=1e-9)


def test_rpy_round_trip_including_gimbal_lock():
    for rpy in [(0.1, 0.2, 0.3), (0.34, -1.5708, 0.0), (-2.0, 1.5707963, 1.0), (0, 0, 3.0)]:
        r = g.matrix_from_rpy(*rpy)
        assert np.allclose(g.matrix_from_rpy(*g.rpy_from_matrix(r)), r, atol=1e-6)


def test_inverse():
    t = random_t(np.random.default_rng(2))
    assert np.allclose(t @ g.inv_t(t), np.eye(4))


def synthetic_samples(x, n, rng, noise_pos=0.0, noise_rot=0.0):
    """Mano en poses de un brazo de 4 GDL (giro en z de la base y en un eje
    horizontal), tablero fijo en la base: B_i = inv(A_i X) T_base_board."""
    board = g.make_t(g.matrix_from_rpy(0.0, 0.3, 0.1), [0.6, 0.05, 0.4])
    a_list, b_list = [], []
    for _ in range(n):
        q1, pitch = rng.uniform(-0.4, 0.4), rng.uniform(-0.5, 0.5)
        a = g.make_t(g.matrix_from_rpy(0.0, pitch, q1),
                     [0.3 + rng.uniform(-0.05, 0.05), rng.uniform(-0.1, 0.1),
                      0.6 + rng.uniform(-0.05, 0.05)])
        b = g.inv_t(a @ x) @ board
        if noise_pos or noise_rot:
            b = b @ g.make_t(g.matrix_from_rpy(*rng.normal(0, noise_rot, 3)),
                             rng.normal(0, noise_pos, 3))
        a_list.append(a)
        b_list.append(b)
    return a_list, b_list


def test_hand_eye_recovers_mount_on_a_4dof_arm():
    pytest.importorskip('cv2')
    rng = np.random.default_rng(3)
    x = g.make_t(g.matrix_from_rpy(-1.2, 0.2, -1.6), [-0.10, 0.01, 0.06])
    a, b = synthetic_samples(x, 15, rng)
    res = g.solve_hand_eye(a, b)
    assert np.allclose(res['x'], x, atol=1e-4)
    assert res['max_pos'] < 1e-4


def test_hand_eye_with_noise_reports_spread():
    pytest.importorskip('cv2')
    rng = np.random.default_rng(4)
    x = g.make_t(g.matrix_from_rpy(-1.2, 0.2, -1.6), [-0.10, 0.01, 0.06])
    a, b = synthetic_samples(x, 15, rng, noise_pos=0.001, noise_rot=0.003)
    res = g.solve_hand_eye(a, b)
    assert np.linalg.norm(res['x'][:3, 3] - x[:3, 3]) < 0.01
    assert 0.0005 < res['max_pos'] < 0.01
    assert math.degrees(g.rotation_spread(a)) > 15.0


def test_mount_from_hand_eye_inverts_the_chain():
    rng = np.random.default_rng(5)
    hand_mount = random_t(rng)
    mount_opt = g.make_t(g.matrix_from_rpy(-math.pi / 2, 0, -math.pi / 2), [0, 0.015, 0])
    hand_opt = hand_mount @ mount_opt
    assert np.allclose(g.mount_from_hand_eye(hand_opt, mount_opt), hand_mount)


def test_deproject_and_depth_median():
    k = np.array([[500.0, 0, 320], [0, 500.0, 240], [0, 0, 1]])
    p = g.deproject(420, 140, 0.5, k)
    assert np.allclose(p, [0.1, -0.1, 0.5])
    depth = np.zeros((480, 640), dtype=np.uint16)
    depth[100:200, 100:200] = 400          # pieza a 0.40 m
    depth[100:110, 100:200] = 900          # borde con fondo: lo quita el shrink
    depth[150, 150] = 0                    # hueco del sensor
    assert g.depth_in_box(depth, (100, 100, 200, 200)) == pytest.approx(0.40)
    assert g.depth_in_box(depth, (500, 400, 520, 420)) is None


def test_box_size_and_filter():
    k = [358.2, 0.0, 321.3, 0.0, 358.2, 179.3, 0.0, 0.0, 1.0]
    w, h = g.box_size_m((300, 100, 343, 186), 0.5, k)          # 43x86 px a 50 cm
    assert abs(w - 0.06) < 1e-3 and abs(h - 0.12) < 1e-3
    assert g.size_ok((0.06, 0.12), [0.04, 0.08], [0.09, 0.18])
    assert not g.size_ok((0.30, 0.40), [0.04, 0.08], [0.09, 0.18])   # caja de cartón
    assert not g.size_ok((0.06, 0.40), [0.04, 0.08], [0.09, 0.18])   # pierna
    assert g.size_ok((0.30, 0.40), [0.0, 0.0], [0.0, 0.0])           # sin límites
