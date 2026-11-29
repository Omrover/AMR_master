"""Tablero ChArUco renderizado con una cámara sintética: la pose PnP sale exacta."""
import math

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')

from amr_perception import geometry as g  # noqa: E402
from amr_perception.board import Board  # noqa: E402

K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])


def flat_homography(board, px_per_m=4000, margin=200):
    """Imagen plana del tablero y homografía tablero (m) -> pixel de esa imagen,
    sacada de las propias esquinas detectadas (el origen y el sentido de y del
    tablero cambian entre versiones de OpenCV)."""
    img = board.image(px_per_m, margin_px=margin)
    ch, ids = board.detect(img)
    h, _ = cv2.findHomography(board.corners3d[ids][:, :2], ch)
    return img, h


def render(board, t_cam_board):
    """Imagen 640x480 del tablero visto con pose t_cam_board (homografía exacta)."""
    img, h_img_board = flat_homography(board)
    r, t = t_cam_board[:3, :3], t_cam_board[:3, 3]
    h_cam_board = K @ np.column_stack([r[:, 0], r[:, 1], t])
    h = h_cam_board @ np.linalg.inv(h_img_board)
    return cv2.warpPerspective(img, h / h[2, 2], (640, 480), flags=cv2.INTER_AREA,
                               borderValue=255)


def front_view(board, rpy, pos):
    """Pose con la cara impresa hacia la cámara, el centro del tablero en pos y un
    giro extra rpy. Si en la hoja los ejes x, y del tablero quedan espejeados
    respecto a los de una imagen, z apunta al observador y hay que voltearlo."""
    _, h = flat_homography(board)
    mirrored = np.linalg.det(h[:2, :2] / h[2, 2]) < 0
    base = g.matrix_from_rpy(math.pi, 0, 0) if mirrored else np.eye(3)
    r = g.matrix_from_rpy(*rpy) @ base
    return g.make_t(r, np.asarray(pos) - r @ board.center3d)


@pytest.mark.parametrize('rpy,pos', [((0.2, -0.15, 0.0), (0.0, 0.0, 0.45)),
                                      ((0.3, 0.2, 0.1), (0.02, -0.01, 0.5))])
def test_pnp_recovers_board_pose(rpy, pos):
    board = Board()
    t = front_view(board, rpy, pos)
    res = board.pose(render(board, t), K, np.zeros(5))
    assert res is not None
    t_est, n, _, err = res
    assert n >= 20 and err < 1.0
    assert np.linalg.norm(t_est[:3, 3] - t[:3, 3]) < 0.002
    assert math.degrees(g.rotation_angle(t_est[:3, :3] @ t[:3, :3].T)) < 0.5


def test_no_board_no_pose():
    assert Board().pose(np.full((480, 640), 255, np.uint8), K, np.zeros(5)) is None
