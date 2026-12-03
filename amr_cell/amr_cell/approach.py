"""Acercamiento final a una mesa con el LiDAR (sin ROS, sin numpy).

Nav2 deja el robot en un punto de espera unos cm más lejos de la mesa; desde ahí se ajusta
una recta a los puntos del escaneo que quedan a la DERECHA del robot (el borde de la mesa o
el tablero de la celda) y el robot se alinea paralelo a ella y se desliza de lado hasta la
distancia de la zona. No depende de AMCL: corrige distancia y orientación respecto a lo que
ve el LiDAR. (3 dic 2026: la aproximación de MPPI al UR3 quedaba lejos y girada.)
"""
import math


def fit_edge(points, x_min=-0.25, x_max=0.25, y_min=-1.0, y_max=-0.15, iters=3, tol=0.03):
    """Recta y = a·x + b por los puntos (x, y) del marco del robot dentro de la franja a la
    derecha. Quita los que se alejan > tol de la recta (patas, gente) y reajusta.
    -> (ángulo rad, distancia m del centro a la recta, n puntos) o None."""
    pts = [(x, y) for x, y in points if x_min <= x <= x_max and y_min <= y <= y_max]
    for _ in range(iters):
        n = len(pts)
        if n < 8:
            return None
        mx = sum(p[0] for p in pts) / n
        my = sum(p[1] for p in pts) / n
        sxx = sum((p[0] - mx) ** 2 for p in pts)
        if sxx < 1e-6:
            return None
        a = sum((p[0] - mx) * (p[1] - my) for p in pts) / sxx
        b = my - a * mx
        den = math.hypot(a, 1.0)
        keep = [p for p in pts if abs(p[1] - (a * p[0] + b)) / den <= tol]
        if len(keep) == len(pts):
            break
        pts = keep
    n = len(pts)
    if n < 8:
        return None
    return math.atan(a), abs(b) / math.hypot(a, 1.0), n


def approach_step(angle, dist, target, k_lin=0.8, k_ang=1.0, v_max=0.06, w_max=0.15,
                  v_min=0.035, w_min=0.10, tol_d=0.012, tol_a=math.radians(1.5)):
    """Una iteración del control. dist/target: distancia del centro al borde (a la derecha).
    -> (vy, wz, listo). vy < 0 = hacia la derecha (hacia la mesa)."""
    err_d = dist - target
    done_d = abs(err_d) <= tol_d
    done_a = abs(angle) <= tol_a
    if done_d and done_a:
        return 0.0, 0.0, True
    vy = 0.0
    if not done_d:
        vy = -max(min(k_lin * err_d, v_max), -v_max)
        if abs(vy) < v_min:                      # las RoboClaw se trababan a casi 0 rpm
            vy = math.copysign(v_min, vy)
    wz = 0.0
    if not done_a:
        # el borde se ve con pendiente a = tan(-θ): girar con +a lo deja paralelo
        wz = max(min(k_ang * angle, w_max), -w_max)
        if abs(wz) < w_min:                      # llantas a >= ~0.45 rad/s (RoboClaw)
            wz = math.copysign(w_min, wz)
    return vy, wz, False
