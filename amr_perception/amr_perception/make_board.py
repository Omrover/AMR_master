"""Genera los PNG para imprimir: el tablero ChArUco y los AprilTag de las piezas de prueba.

    ros2 run amr_perception make_board                    # ~/charuco_7x5_35mm.png
    ros2 run amr_perception make_board --tags 1 2 3 --tag-size 0.04

Los PNG llevan los DPI en el archivo: imprímelos a "tamaño real / 100 %" (sin
"ajustar a página"). Después MIDE un cuadro con regla y pon esa medida en
square_size (config/perception.yaml); marker_size se escala igual.
"""
import argparse
import os
import struct
import zlib

import cv2

from amr_perception import markers
from amr_perception.board import DEFAULT, Board


def png_with_dpi(img, path, dpi):
    ok, buf = cv2.imencode('.png', img)
    if not ok:
        raise RuntimeError('no se pudo codificar el PNG')
    data = buf.tobytes()
    ppm = int(round(dpi / 0.0254))
    body = b'pHYs' + struct.pack('>IIB', ppm, ppm, 1)
    chunk = struct.pack('>I', 9) + body + struct.pack('>I', zlib.crc32(body) & 0xffffffff)
    at = 8 + 25  # firma PNG + chunk IHDR
    with open(path, 'wb') as f:
        f.write(data[:at] + chunk + data[at:])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--squares-x', type=int, default=DEFAULT['squares_x'])
    ap.add_argument('--squares-y', type=int, default=DEFAULT['squares_y'])
    ap.add_argument('--square', type=float, default=DEFAULT['square_size'])
    ap.add_argument('--marker', type=float, default=DEFAULT['marker_size'])
    ap.add_argument('--dictionary', default=DEFAULT['dictionary'])
    ap.add_argument('--dpi', type=int, default=300)
    ap.add_argument('--tags', type=int, nargs='*', default=[1, 2, 3])  # el 0 es el del dock
    ap.add_argument('--tag-size', type=float, default=0.04, help='m, lado negro del tag')
    ap.add_argument('--tag-family', default='36h11')
    ap.add_argument('--out', default=os.path.expanduser('~'))
    a = ap.parse_args()
    px_per_m = a.dpi / 0.0254
    margin = int(round(0.01 * px_per_m))
    b = Board(a.squares_x, a.squares_y, a.square, a.marker, a.dictionary)
    path = os.path.join(a.out, f'charuco_{a.squares_x}x{a.squares_y}_'
                               f'{round(1000 * a.square)}mm.png')
    png_with_dpi(b.image(px_per_m, margin), path, a.dpi)
    print(f'{path}: {1000 * a.squares_x * a.square:.0f} x {1000 * a.squares_y * a.square:.0f}'
          f' mm, cuadro {1000 * a.square:.1f} mm, marcador {1000 * a.marker:.1f} mm')
    for tid in a.tags:
        side = int(round(a.tag_size * px_per_m))
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, markers.FAMILIES[a.tag_family]))
        img = (cv2.aruco.generateImageMarker(d, tid, side) if hasattr(cv2.aruco,
               'generateImageMarker') else cv2.aruco.drawMarker(d, tid, side))
        img = cv2.copyMakeBorder(img, margin, margin, margin, margin, cv2.BORDER_CONSTANT,
                                 value=255)
        tpath = os.path.join(a.out, f'tag{a.tag_family}_{tid}_{round(1000 * a.tag_size)}mm.png')
        png_with_dpi(img, tpath, a.dpi)
        print(f'{tpath}: tag {tid}, {1000 * a.tag_size:.0f} mm')


if __name__ == '__main__':
    main()
