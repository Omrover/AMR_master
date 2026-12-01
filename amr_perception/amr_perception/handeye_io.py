"""Muestras y resultado de la calibración hand-eye en YAML, sin ROS.

El nodo handeye guarda TODAS las muestras en samples_file cada vez que captura una,
así que si algo falla no se pierde la secuencia. `handeye_solve` recalcula desde ese
archivo, sin ROS ni el robot:

    ros2 run amr_perception handeye_solve                      # ~/handeye_samples.yaml
    ros2 run amr_perception handeye_solve --samples otra.yaml --out resultado.yaml

Todo lo que se escribe son tipos de Python (float, int, str, list): yaml.safe_dump no
sabe escribir numpy.float64, y round() de un numpy.float64 sigue siendo numpy.
"""
import argparse
import math
import os

import numpy as np
import yaml

from amr_perception import geometry as g

SAMPLES = '~/handeye_samples.yaml'
RESULT = '~/handeye_result.yaml'


def num(v, nd=2):
    return round(float(v), nd)


def vec(v, nd):
    """'x y z' con nd decimales, para pegarlo tal cual en params.xacro."""
    return ' '.join(f'{float(x):.{nd}f}' for x in v)


def mat(t):
    return [[num(x, 6) for x in row] for row in np.asarray(t, dtype=np.float64)]


def samples_doc(samples, t_mount_opt, t_hand_mount_urdf, frames):
    """samples = [(T_base_hand, T_cam_board, esquinas, err_px)] -> dict para YAML."""
    return {
        'frames': {k: str(v) for k, v in frames.items()},
        't_mount_optical': None if t_mount_opt is None else mat(t_mount_opt),
        't_hand_mount_urdf': None if t_hand_mount_urdf is None else mat(t_hand_mount_urdf),
        'samples': [{'base_hand': mat(a), 'cam_board': mat(b), 'corners': int(n),
                     'reproj_px': num(err, 3)} for a, b, n, err in samples],
    }


def load_samples(path):
    with open(os.path.expanduser(path), encoding='utf-8') as f:
        doc = yaml.safe_load(f)
    samples = [(np.array(s['base_hand']), np.array(s['cam_board']), s['corners'],
                s['reproj_px']) for s in doc.get('samples') or []]
    as_t = lambda k: None if doc.get(k) is None else np.array(doc[k])  # noqa: E731
    return samples, as_t('t_mount_optical'), as_t('t_hand_mount_urdf')


def write_yaml(path, data):
    """Escribe a un temporal y lo renombra: nunca deja el archivo a medias."""
    path = os.path.expanduser(path)
    text = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)   # falla ANTES de abrir
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        f.write(text)
    os.replace(tmp, path)


def solve_report(samples, t_mount_opt, t_hand_mount_urdf):
    """Calibra y arma (resultado para YAML, mensaje). ValueError si falta algo."""
    if len(samples) < 5:
        raise ValueError(f'{len(samples)} muestras: hacen falta 5 o más (mejor 12-15)')
    if t_mount_opt is None or t_hand_mount_urdf is None:
        raise ValueError('falta la TF soporte -> óptico o mano -> soporte (¿driver y URDF?)')
    a = [np.asarray(s[0], dtype=np.float64) for s in samples]
    b = [np.asarray(s[1], dtype=np.float64) for s in samples]
    res = g.solve_hand_eye(a, b)
    t_hand_mount = g.mount_from_hand_eye(res['x'], np.asarray(t_mount_opt, dtype=np.float64))
    xyz = t_hand_mount[:3, 3]
    rpy = g.rpy_from_matrix(t_hand_mount[:3, :3])
    old = np.asarray(t_hand_mount_urdf, dtype=np.float64)
    dpos = 1000.0 * float(np.linalg.norm(xyz - old[:3, 3]))
    drot = math.degrees(g.rotation_angle(t_hand_mount[:3, :3] @ old[:3, :3].T))
    pos_err = np.asarray(res['pos_err'], dtype=np.float64)
    rms = 1000.0 * float(np.sqrt(np.mean(np.square(pos_err))))
    worst = int(np.argmax(pos_err))
    out = {
        'camera_mount_xyz': vec(xyz, 5),
        'camera_mount_rpy': vec(rpy, 4),
        'method': str(res['method']),
        'samples': len(samples),
        'rotation_spread_deg': num(math.degrees(g.rotation_spread(a)), 1),
        'board_still_rms_mm': num(rms),
        'board_still_max_mm': num(1000.0 * res['max_pos']),
        'board_still_max_deg': num(math.degrees(float(np.max(res['rot_err'])))),
        'worst_sample': worst + 1,
        'change_vs_urdf_mm': num(dpos, 1),
        'change_vs_urdf_deg': num(drot),
        'urdf_before_xyz': vec(old[:3, 3], 5),
        'urdf_before_rpy': vec(g.rpy_from_matrix(old[:3, :3]), 4),
        'methods': {str(k): {'rms_mm': num(1000.0 * v[0]), 'max_mm': num(1000.0 * v[1]),
                             'max_deg': num(v[2])} for k, v in res['summary'].items()},
        'per_sample_mm': [num(1000.0 * e, 2) for e in pos_err],
    }
    msg = (f'{out["method"]}: el tablero queda quieto a {rms:.1f} mm rms '
           f'(peor {out["board_still_max_mm"]:.1f} mm, muestra {worst + 1}) con '
           f'{len(samples)} muestras. camera_mount_xyz="{out["camera_mount_xyz"]}" '
           f'camera_mount_rpy="{out["camera_mount_rpy"]}" (cambia {dpos:.1f} mm y '
           f'{drot:.1f}° vs la URDF)')
    return out, msg


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--samples', default=SAMPLES)
    ap.add_argument('--out', default=RESULT)
    ap.add_argument('--drop', type=int, nargs='*', default=[],
                    help='muestras a descartar (1 = la primera), p. ej. la peor')
    args = ap.parse_args()
    samples, t_mount_opt, t_hand_mount = load_samples(args.samples)
    samples = [s for i, s in enumerate(samples, 1) if i not in set(args.drop)]
    try:
        out, msg = solve_report(samples, t_mount_opt, t_hand_mount)
    except (RuntimeError, ValueError) as e:
        raise SystemExit(f'FALLÓ: {e}')
    write_yaml(args.out, out)
    print(msg)
    print(f'Guardado en {os.path.expanduser(args.out)}')


if __name__ == '__main__':
    main()
