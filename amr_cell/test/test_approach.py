"""Acercamiento final con el LiDAR (sin ROS)."""
import math

from amr_cell import approach as ap


def edge_points(dist, theta_deg, step=0.01, noise=0.0):
    """Puntos de un borde recto a la derecha del robot: a dist del centro, el robot girado
    theta respecto al borde (el borde se ve rotado -theta)."""
    t = math.radians(-theta_deg)
    pts = []
    for i in range(-40, 41):
        s = i * step
        # borde en el marco del borde: (s, -dist); rotado al marco del robot
        x, y = s, -dist
        pts.append((x * math.cos(t) - y * math.sin(t), x * math.sin(t) + y * math.cos(t)))
    return pts


def test_fit_edge_distance_and_angle():
    r = ap.fit_edge(edge_points(0.45, 6.0))
    assert r is not None
    ang, dist, n = r
    assert abs(dist - 0.45) < 0.005
    assert abs(math.degrees(ang) + 6.0) < 0.3      # pendiente = tan(-θ)
    assert n > 20


def test_fit_edge_ignores_outliers_and_empty():
    pts = edge_points(0.40, 0.0) + [(0.0, -0.20), (0.05, -0.22), (0.1, -0.9)]
    ang, dist, _ = ap.fit_edge(pts)
    assert abs(dist - 0.40) < 0.005 and abs(ang) < 0.01
    assert ap.fit_edge([(0.0, 0.5), (0.1, 0.5)]) is None   # nada a la derecha


def test_step_moves_right_when_far_and_turns_to_align():
    vy, wz, done = ap.approach_step(math.radians(-6.0), 0.48, 0.33)
    assert not done and vy < 0 and abs(vy) <= 0.06
    assert wz < 0                                     # gira hasta quedar paralelo
    vy, wz, done = ap.approach_step(0.0, 0.30, 0.33)
    assert vy > 0 and wz == 0.0                       # demasiado cerca: se aleja
    assert ap.approach_step(math.radians(0.5), 0.335, 0.33)[2]


def test_closed_loop_converges():
    dist, theta = 0.50, 8.0                           # 17 cm lejos y girado 8°
    for _ in range(400):
        ang, d, _ = ap.fit_edge(edge_points(dist, theta))
        vy, wz, done = ap.approach_step(ang, d, 0.33)
        if done:
            break
        dt = 0.1
        dist += vy * dt                               # vy < 0 acerca (la mesa está a -y)
        theta += math.degrees(wz * dt)
    assert done
    assert abs(dist - 0.33) <= 0.013 and abs(theta) <= 1.6
