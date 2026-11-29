"""Tablero ChArUco para la calibración hand-eye y la prueba PnP.

Compatible con OpenCV 4.6 (python3-opencv de Ubuntu 24.04) y >= 4.7, que cambió la
API de aruco. El tablero por defecto (7 x 5 cuadros de 35 mm, DICT_4X4_50) cabe en
una hoja carta/A4 horizontal. Tiene número impar de filas a propósito: OpenCV 4.6
cambió el patrón de los tableros con filas pares y así no importa con qué versión
se imprima.

IMPORTANTE: después de imprimir, mide un cuadro con regla y usa esa medida
(square_size); la impresora casi nunca respeta la escala exacta. marker_size se
escala en la misma proporción.
"""
import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

DEFAULT = {'squares_x': 7, 'squares_y': 5, 'square_size': 0.035, 'marker_size': 0.026,
           'dictionary': 'DICT_4X4_50'}


class Board:

    def __init__(self, squares_x=7, squares_y=5, square_size=0.035, marker_size=0.026,
                 dictionary='DICT_4X4_50'):
        if cv2 is None:
            raise RuntimeError('OpenCV (python3-opencv) no está instalado')
        self.size = (int(squares_x), int(squares_y))
        self.square = float(square_size)
        self.marker = float(marker_size)
        self.dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        if hasattr(cv2.aruco, 'CharucoDetector'):      # OpenCV >= 4.7
            self.board = cv2.aruco.CharucoBoard(self.size, self.square, self.marker, self.dict)
            self.detector = cv2.aruco.CharucoDetector(self.board)
            self.corners3d = np.asarray(self.board.getChessboardCorners(), dtype=np.float64)
        else:                                          # OpenCV 4.6
            self.board = cv2.aruco.CharucoBoard_create(self.size[0], self.size[1],
                                                       self.square, self.marker, self.dict)
            self.detector = None
            self.corners3d = np.asarray(self.board.chessboardCorners, dtype=np.float64)
        self.corners3d = self.corners3d.reshape(-1, 3)
        # Centro del tablero (frame-independiente: la prueba PnP lo compara con cinta).
        self.center3d = self.corners3d.mean(axis=0)

    def image(self, px_per_m, margin_px=0):
        w = int(round(self.size[0] * self.square * px_per_m))
        h = int(round(self.size[1] * self.square * px_per_m))
        if hasattr(self.board, 'generateImage'):
            img = self.board.generateImage((w, h), marginSize=0, borderBits=1)
        else:
            img = self.board.draw((w, h), marginSize=0, borderBits=1)
        if margin_px:
            img = cv2.copyMakeBorder(img, margin_px, margin_px, margin_px, margin_px,
                                     cv2.BORDER_CONSTANT, value=255)
        return img

    def detect(self, gray):
        """(esquinas Nx2, ids N) de las esquinas interiores vistas, o (None, None)."""
        if self.detector is not None:
            ch, ids, _, _ = self.detector.detectBoard(gray)
        else:
            params = cv2.aruco.DetectorParameters_create()
            corners, mids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=params)
            if mids is None or len(mids) == 0:
                return None, None
            _, ch, ids = cv2.aruco.interpolateCornersCharuco(corners, mids, gray, self.board)
        if ids is None or ch is None or len(ids) == 0:
            return None, None
        return np.asarray(ch, dtype=np.float64).reshape(-1, 2), np.asarray(ids).reshape(-1)

    def pose(self, gray, k, dist, min_corners=8):
        """Pose del tablero en el frame óptico: (T 4x4, n esquinas, esquinas, error de
        reproyección en px) o None. Exige min_corners que no estén en una sola línea."""
        ch, ids = self.detect(gray)
        if ids is None or len(ids) < min_corners:
            return None
        obj = self.corners3d[ids]
        # Esquinas colineales (una sola fila o columna) no fijan la pose.
        if np.linalg.matrix_rank(obj - obj.mean(axis=0), tol=1e-6) < 2:
            return None
        k = np.asarray(k, dtype=np.float64).reshape(3, 3)
        dist = np.asarray(dist, dtype=np.float64).reshape(-1)
        ok, rvec, tvec = cv2.solvePnP(obj, ch, k, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            return None
        proj, _ = cv2.projectPoints(obj, rvec, tvec, k, dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - ch) ** 2, axis=1))))
        t = np.eye(4)
        t[:3, :3] = cv2.Rodrigues(rvec)[0]
        t[:3, 3] = tvec.reshape(3)
        return t, len(ids), ch, err
