"""Relocalización con el LiDAR: alinea un escaneo con el mapa en una ventana chica alrededor
de la pose que da AMCL (chamfer sobre la transformada de distancia del mapa).

AMCL arranca en la pose fija de set_initial_pose o en la 2D Pose Estimate de RViz; si esa
pose sale unos grados chueca, la arrastra y el robot llega girado o "dentro" de la mesa en el
costmap (Start occupied). Con esto, cell_teach localizar y optix_bridge corrigen AMCL con
/initialpose usando la pose que mide el propio LiDAR. Sin ROS: lo prueban los tests.
"""
import math

import numpy as np

OCCUPIED = 65            # OccupancyGrid: 0..100; >= 65 = ocupado (occupied_thresh de map_server)
INLIER_M = 0.05          # un punto "alineado" queda a menos de 5 cm de un obstáculo del mapa


def _edt(mask):
    """Distancia (en celdas, entre centros) de cada celda a la celda True más cercana."""
    try:
        import cv2
        src = np.where(mask, 0, 255).astype(np.uint8)
        return cv2.distanceTransform(src, cv2.DIST_L2, 5).astype(np.float32)
    except ImportError:                                   # respaldo (solo tests)
        from scipy.ndimage import distance_transform_edt
        return distance_transform_edt(~mask).astype(np.float32)


def distance_field(occ):
    """Distancia con signo (celdas) al borde entre libre y ocupado: + afuera, - adentro, y
    0 justo en la cara del obstáculo, que es donde pega el láser (interpolando entre +1 y -1).
    Así un punto metido en un obstáculo grueso no "cuesta" cero en cualquier lugar."""
    d_out = _edt(occ)
    d_in = _edt(~occ)
    return np.where(occ, -d_in, d_out).astype(np.float32)


class MapMatcher:
    """grid: int [filas, cols] como OccupancyGrid (fila 0 = y del origen, -1 desconocido)."""

    def __init__(self, grid, resolution, origin_xy, cap=0.25):
        grid = np.asarray(grid)
        self.res = float(resolution)
        self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
        self.h, self.w = grid.shape
        self.cap = float(cap)
        lim = self.cap / self.res + 1.0
        self.sdf = np.clip(distance_field(grid >= OCCUPIED), -lim, lim)

    @classmethod
    def from_msg(cls, msg, cap=0.25):
        info = msg.info
        grid = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        return cls(grid, info.resolution, (info.origin.position.x, info.origin.position.y), cap)

    def lookup(self, x, y):
        """Costo (m) en puntos del mapa, con interpolación bilineal entre centros de celda."""
        u = (np.asarray(x) - self.ox) / self.res - 0.5
        v = (np.asarray(y) - self.oy) / self.res - 0.5
        c0 = np.floor(u).astype(np.int64)
        r0 = np.floor(v).astype(np.int64)
        fu, fv = u - c0, v - r0
        inside = (c0 >= 0) & (c0 < self.w - 1) & (r0 >= 0) & (r0 < self.h - 1)
        d = np.full(np.shape(u), self.cap, dtype=np.float64)
        c, r, a, b = c0[inside], r0[inside], fu[inside], fv[inside]
        S = self.sdf
        s = np.abs((1 - a) * (1 - b) * S[r, c] + a * (1 - b) * S[r, c + 1]
                   + (1 - a) * b * S[r + 1, c] + a * b * S[r + 1, c + 1])
        # entre los centros a cada lado de la cara la distancia con signo va de +1 a -1
        # (pendiente 2); más lejos, |sdf| - 0.5 celdas. Continua y con mínimo en la cara.
        d[inside] = np.minimum(np.where(s <= 1.0, 0.5 * s, s - 0.5) * self.res, self.cap)
        return d

    def cost(self, pts, pose):
        """Distancia media (truncada) de los puntos del robot puestos en `pose` al mapa, y la
        fracción de puntos alineados."""
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        d = self.lookup(x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1])
        return float(d.mean()), float((d < INLIER_M).mean())

    def _search(self, pts, center, xy_win, xy_step, yaw_win, yaw_step):
        n = max(1, int(round(xy_win / xy_step)))          # rejilla simétrica: incluye 0
        offs = xy_step * np.arange(-n, n + 1)
        dx, dy = np.meshgrid(offs, offs)
        dx, dy = dx.ravel(), dy.ravel()
        best = (np.inf, center)
        k = max(1, int(round(yaw_win / yaw_step)))
        for dyaw in yaw_step * np.arange(-k, k + 1):
            yaw = center[2] + dyaw
            c, s = math.cos(yaw), math.sin(yaw)
            px = c * pts[:, 0] - s * pts[:, 1]
            py = s * pts[:, 0] + c * pts[:, 1]
            d = self.lookup(center[0] + dx[:, None] + px[None, :],
                            center[1] + dy[:, None] + py[None, :]).mean(axis=1)
            i = int(np.argmin(d))
            if d[i] < best[0]:
                best = (float(d[i]), (center[0] + dx[i], center[1] + dy[i], yaw))
        return best

    def match(self, pts, prior, xy_win=0.30, yaw_win_deg=12.0):
        """Mejor pose del robot cerca de `prior` (x, y, yaw) para los puntos `pts` [N, 2] en
        base_footprint. -> dict con pose, cost, inliers, y los del prior."""
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 2)
        yaw_win = math.radians(yaw_win_deg)
        _, p = self._search(pts, tuple(prior), xy_win, 0.03, yaw_win, math.radians(1.0))
        _, p = self._search(pts, p, 0.03, 0.01, math.radians(1.0), math.radians(0.25))
        cost, inl = self.cost(pts, p)
        cost0, inl0 = self.cost(pts, prior)
        if cost0 <= cost:                     # AMCL ya estaba en el mejor ajuste
            p, cost, inl = tuple(prior), cost0, inl0
        edge = (abs(p[0] - prior[0]) > xy_win - 0.02 or abs(p[1] - prior[1]) > xy_win - 0.02
                or abs(_wrap(p[2] - prior[2])) > yaw_win - math.radians(0.5))
        return {'pose': (float(p[0]), float(p[1]), _wrap(float(p[2]))), 'cost': cost,
                'inliers': inl, 'prior_cost': cost0, 'prior_inliers': inl0, 'at_edge': edge,
                'n': len(pts)}


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def scan_points(ranges, angle_min, angle_inc, range_min, range_max, laser_in_base, max_pts=360):
    """LaserScan -> puntos [N, 2] en base_footprint. laser_in_base = (x, y, yaw) del láser."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(range_min, 0.12)) & (r < min(range_max, 8.0))
    r, a = r[ok], a[ok]
    if len(r) > max_pts:
        k = np.linspace(0, len(r) - 1, max_pts).astype(int)
        r, a = r[k], a[k]
    lx, ly, lyaw = laser_in_base
    return np.stack([lx + r * np.cos(a + lyaw), ly + r * np.sin(a + lyaw)], axis=1)


def verdict(res, good=0.80, fair=0.60, gain=0.15):
    """(¿usar la corrección?, explicación). Se acepta un ajuste muy bueno (>= good de los
    puntos sobre el mapa; en la celda la pose correcta da ~87 %), o uno regular si mejora
    claramente a AMCL. Un pasillo da mínimos falsos con ~70 %: esos no se aceptan."""
    if res['n'] < 40:
        return False, f'muy pocos puntos del LiDAR ({res["n"]})'
    if res['at_edge']:
        return False, 'el mejor ajuste quedó en el borde de la ventana (¿muy perdido?)'
    if res['cost'] > res['prior_cost'] + 1e-4:
        return False, 'no mejora a AMCL'
    inl, inl0 = res['inliers'], res['prior_inliers']
    if inl >= good or (inl >= fair and inl >= inl0 + gain):
        return True, 'ok'
    return False, (f'solo {inl * 100:.0f} % de los puntos coincide con el mapa (AMCL: '
                   f'{inl0 * 100:.0f} %); ¿el mapa cambió, hay gente/cajas nuevas o está '
                   'muy perdido?')


def correction(prior, pose):
    """(dx, dy, distancia, dyaw en grados) de prior a pose."""
    dx, dy = pose[0] - prior[0], pose[1] - prior[1]
    return dx, dy, math.hypot(dx, dy), math.degrees(_wrap(pose[2] - prior[2]))
