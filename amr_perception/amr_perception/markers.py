"""AprilTag/ArUco con OpenCV 4.6 (Ubuntu 24.04) y >= 4.7: la "pieza" de prueba
mientras no existe el detector entrenado (un tag pegado en la cara de la pieza)."""
import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

FAMILIES = {'36h11': 'DICT_APRILTAG_36h11', '25h9': 'DICT_APRILTAG_25h9',
            '16h5': 'DICT_APRILTAG_16h5', '4x4_50': 'DICT_4X4_50'}


def detect(gray, family='36h11'):
    """Lista de (id, esquinas 4x2: sup-izq, sup-der, inf-der, inf-izq)."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILIES[family]))
    # En 4.6 DetectorParameters() sin _create hace segfault en detectMarkers.
    params = (cv2.aruco.DetectorParameters_create()
              if hasattr(cv2.aruco, 'DetectorParameters_create')
              else cv2.aruco.DetectorParameters())
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(d, params).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=params)
    if ids is None:
        return []
    return [(int(i), c.reshape(4, 2).astype(np.float64)) for i, c in zip(ids.flatten(), corners)]


def tag_center_depth(corners, size, k, dist):
    """Distancia (z en el frame óptico) del centro del tag por PnP, o None. Respaldo
    cuando la profundidad del sensor tiene huecos sobre el tag (superficies brillantes)."""
    h = size / 2.0
    obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
    flag = getattr(cv2, 'SOLVEPNP_IPPE_SQUARE', cv2.SOLVEPNP_ITERATIVE)
    ok, _, tvec = cv2.solvePnP(obj, np.asarray(corners, dtype=np.float64), k,
                               np.asarray(dist, dtype=np.float64).reshape(-1), flags=flag)
    return float(tvec[2, 0]) if ok else None
