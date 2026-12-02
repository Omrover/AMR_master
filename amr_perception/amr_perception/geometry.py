"""Geometría de la cámara eye-in-hand: transformaciones, hand-eye y deproyección.

Puro numpy (OpenCV solo para calibrateHandEye), así se prueba sin ROS. Convenciones:

- T_a_b: matriz 4x4 que lleva puntos del frame b al frame a (la pose de b en a),
  igual que lookup_transform(a, b).
- Frame óptico (REP-103): z hacia adelante, x a la derecha, y hacia abajo en la imagen.
- rpy como en URDF: R = Rz(yaw) @ Ry(pitch) @ Rx(roll).
"""
import math

import numpy as np

try:  # OpenCV es opcional para lo que no es hand-eye (pruebas sin cv2)
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


# ----------------------------------------------------------------- transformaciones

def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(r):
    """(x, y, z, w) de una matriz de rotación 3x3."""
    r = np.asarray(r, dtype=np.float64)
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0.0:
        s = 2.0 * math.sqrt(tr + 1.0)
        w, x = 0.25 * s, (r[2, 1] - r[1, 2]) / s
        y, z = (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2])
        w, x = (r[2, 1] - r[1, 2]) / s, 0.25 * s
        y, z = (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = 2.0 * math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2])
        w, x = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s
        y, z = 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1])
        w, x = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s
        y, z = (r[1, 2] + r[2, 1]) / s, 0.25 * s
    return x, y, z, w


def make_t(r, t):
    out = np.eye(4)
    out[:3, :3] = np.asarray(r, dtype=np.float64).reshape(3, 3)
    out[:3, 3] = np.asarray(t, dtype=np.float64).reshape(3)
    return out


def inv_t(t):
    r, p = t[:3, :3], t[:3, 3]
    return make_t(r.T, -r.T @ p)


def from_tf(transform):
    """4x4 de un geometry_msgs/Transform (o TransformStamped.transform)."""
    tr, q = transform.translation, transform.rotation
    return make_t(quat_to_matrix(q.x, q.y, q.z, q.w), [tr.x, tr.y, tr.z])


def matrix_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def rpy_from_matrix(r):
    """(roll, pitch, yaw) URDF de una matriz 3x3. Con pitch = ±90° (como el soporte
    de la cámara) roll y yaw no son únicos: se devuelve yaw = 0 y todo el giro en roll."""
    r = np.asarray(r, dtype=np.float64)
    cp = math.hypot(r[0, 0], r[1, 0])
    pitch = math.atan2(-r[2, 0], cp)
    if cp < 1e-9:
        yaw = 0.0
        roll = math.atan2(-r[1, 2], r[1, 1])
    else:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    return roll, pitch, yaw


def rotation_angle(r):
    """Ángulo (rad) de una rotación 3x3."""
    c = (np.trace(np.asarray(r)) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, c)))


def mean_rotation(rs):
    """Promedio de rotaciones (proyección de la suma a SO(3))."""
    u, _, vt = np.linalg.svd(sum(np.asarray(r) for r in rs))
    m = u @ vt
    if np.linalg.det(m) < 0:
        u[:, -1] *= -1
        m = u @ vt
    return m


# ----------------------------------------------------------------- hand-eye

HAND_EYE_METHODS = ('TSAI', 'PARK', 'HORAUD', 'ANDREFF', 'DANIILIDIS')


def board_in_base(t_base_hand, t_cam_board, t_hand_cam):
    """Pose del tablero en la base para cada muestra: base<-mano<-cámara<-tablero."""
    return [a @ t_hand_cam @ b for a, b in zip(t_base_hand, t_cam_board)]


def consistency(t_base_hand, t_cam_board, t_hand_cam):
    """Qué tan quieto queda el tablero (que no se movió) visto desde cada muestra.

    Devuelve (errores de posición en m, errores de giro en rad, pose media 4x4).
    Es la medida de calidad de la calibración: con la X correcta todas las muestras
    ponen el tablero en el mismo lugar."""
    poses = board_in_base(t_base_hand, t_cam_board, t_hand_cam)
    p_mean = np.mean([p[:3, 3] for p in poses], axis=0)
    r_mean = mean_rotation([p[:3, :3] for p in poses])
    dpos = [float(np.linalg.norm(p[:3, 3] - p_mean)) for p in poses]
    drot = [rotation_angle(p[:3, :3] @ r_mean.T) for p in poses]
    return dpos, drot, make_t(r_mean, p_mean)


def solve_hand_eye(t_base_hand, t_cam_board, methods=HAND_EYE_METHODS):
    """X = T_mano_cámara (eye-in-hand) a partir de N muestras (mano en la base fija y
    tablero en la cámara). Prueba los métodos de OpenCV y se queda con el que deja
    el tablero más quieto. Devuelve dict con X, método, errores por muestra y el
    resumen de todos los métodos."""
    if cv2 is None:
        raise RuntimeError('OpenCV (python3-opencv) no está instalado')
    if len(t_base_hand) < 3 or len(t_base_hand) != len(t_cam_board):
        raise ValueError('hacen falta al menos 3 muestras (mejor 12 o más)')
    r_g = [a[:3, :3] for a in t_base_hand]
    t_g = [a[:3, 3].reshape(3, 1) for a in t_base_hand]
    r_t = [b[:3, :3] for b in t_cam_board]
    t_t = [b[:3, 3].reshape(3, 1) for b in t_cam_board]
    best, summary = None, {}
    for name in methods:
        flag = getattr(cv2, 'CALIB_HAND_EYE_' + name, None)
        if flag is None:
            continue
        try:
            r, t = cv2.calibrateHandEye(r_g, t_g, r_t, t_t, method=flag)
        except cv2.error:
            continue
        x = make_t(r, t)
        if not np.all(np.isfinite(x)):
            continue
        dpos, drot, board = consistency(t_base_hand, t_cam_board, x)
        score = max(dpos)
        summary[name] = (float(np.sqrt(np.mean(np.square(dpos)))), score,
                         float(np.degrees(max(drot))))
        if best is None or score < best['max_pos']:
            best = {'x': x, 'method': name, 'pos_err': dpos, 'rot_err': drot,
                    'max_pos': score, 'board_in_base': board}
    if best is None:
        raise RuntimeError('calibrateHandEye no dio solución: ¿muestras con poco giro?')
    best['summary'] = summary
    return best


def rotation_spread(t_base_hand):
    """Giro máximo (rad) entre las poses de la mano: con menos de ~15° la
    calibración queda mal condicionada."""
    rs = [a[:3, :3] for a in t_base_hand]
    return max((rotation_angle(a @ b.T) for a in rs for b in rs), default=0.0)


def mount_from_hand_eye(t_hand_optical, t_mount_optical):
    """T_mano_soporte (lo que va en camera_mount_xyz/rpy) a partir de la X medida
    (mano -> frame óptico) y de lo que ya se sabe entre el soporte y el frame óptico
    (URDF camera_link_rpy + la TF fija del driver camera_link -> óptico)."""
    return t_hand_optical @ inv_t(t_mount_optical)


# ----------------------------------------------------------------- deproyección

def deproject(u, v, z, k):
    """Pixel (u, v) con profundidad z (m, a lo largo del eje óptico) -> punto 3D en
    el frame óptico: X = (u - cx) z / fx, Y = (v - cy) z / fy."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    return np.array([(u - k[0, 2]) * z / k[0, 0], (v - k[1, 2]) * z / k[1, 1], z])


def horizontal_dir(origin, point):
    """Dirección unitaria horizontal (z = 0) de origin hacia point; ceros si point está
    justo arriba o abajo. Sirve para meterse en la pieza en la dirección en que la ve
    la cámara (de la cara vista hacia su centro)."""
    v = np.asarray(point, dtype=np.float64) - np.asarray(origin, dtype=np.float64)
    v[2] = 0.0
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else np.zeros(3)


def box_size_m(box, z, k):
    """(ancho, alto) en m de una caja (u0, v0, u1, v1) en pixeles vista a la profundidad z."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    return ((box[2] - box[0]) * z / k[0, 0], (box[3] - box[1]) * z / k[1, 1])


def size_ok(wh, size_min, size_max):
    """¿(ancho, alto) dentro de [size_min, size_max]? Un 0 en un límite = sin ese límite."""
    for v, lo, hi in zip(wh, size_min, size_max):
        if (lo > 0.0 and v < lo) or (hi > 0.0 and v > hi):
            return False
    return True


def ray_plane_z(t_out_cam, u, v, k, plane_z):
    """Dónde corta el rayo del pixel (u, v) al plano horizontal z = plane_z del frame de
    salida. Devuelve (punto 3D en ese frame, profundidad óptica) o None si el rayo no
    llega al plano hacia adelante."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    d = t_out_cam[:3, :3] @ np.array([(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], 1.0])
    o = t_out_cam[:3, 3]
    if abs(d[2]) < 1e-9:
        return None
    s = (plane_z - o[2]) / d[2]
    if s <= 0.0:
        return None
    return o + s * d, float(s)


def plane_height(depth, k, t_out_cam, scale=0.001, exclude=(), margin=10, z_min=0.15,
                 z_max=1.5, step=2, min_px=200):
    """Altura (z en el frame de salida) de la superficie donde están las piezas: mediana de
    los pixeles válidos de la mitad de abajo de la imagen de profundidad, fuera de las cajas
    `exclude` (u0, v0, u1, v1, en pixeles de esa imagen) más `margin`. k es la de ESA
    imagen. None si quedan menos de min_px pixeles válidos (cada `step`)."""
    k = np.asarray(k, dtype=np.float64).reshape(3, 3)
    h, w = depth.shape[:2]
    mask = np.zeros((h, w), dtype=bool)
    mask[h // 2::step, ::step] = True
    for u0, v0, u1, v1 in exclude:
        mask[max(0, int(v0) - margin):max(0, int(v1) + margin + 1),
             max(0, int(u0) - margin):max(0, int(u1) + margin + 1)] = False
    z = depth.astype(np.float64) * scale
    mask &= np.isfinite(z) & (z > z_min) & (z < z_max)
    vv, uu = np.nonzero(mask)
    if vv.size < min_px:
        return None
    zz = z[vv, uu]
    pc = np.stack([(uu - k[0, 2]) * zz / k[0, 0], (vv - k[1, 2]) * zz / k[1, 1], zz], axis=1)
    return float(np.median(pc @ t_out_cam[2, :3] + t_out_cam[2, 3]))


def depth_in_box(depth, box, scale=0.001, shrink=0.5, z_min=0.15, z_max=3.0, min_valid=10):
    """Mediana de la profundidad (m) dentro de la caja (u0, v0, u1, v1), reducida al
    centro por `shrink` (0.5 = la mitad central: evita el fondo en los bordes).
    Ignora ceros (huecos del sensor) y lecturas fuera de [z_min, z_max]. None si
    quedan menos de min_valid pixeles."""
    h, w = depth.shape[:2]
    u0, v0, u1, v1 = box
    cu, cv_, hu, hv = (u0 + u1) / 2.0, (v0 + v1) / 2.0, (u1 - u0) * shrink / 2.0, \
        (v1 - v0) * shrink / 2.0
    a, b = max(0, int(math.floor(cu - hu))), min(w, int(math.ceil(cu + hu)) + 1)
    c, d = max(0, int(math.floor(cv_ - hv))), min(h, int(math.ceil(cv_ + hv)) + 1)
    if a >= b or c >= d:
        return None
    z = depth[c:d, a:b].astype(np.float64).ravel() * scale
    z = z[np.isfinite(z) & (z > z_min) & (z < z_max)]
    if z.size < min_valid:
        return None
    return float(np.median(z))
