"""Protocolo del ncs_server, parseo del SSD y cliente, sin NCS1 ni OpenVINO."""
import argparse
import os
import socket
import threading

import numpy as np
import pytest

from amr_perception import detectors as dt
from amr_perception import geometry as g
from amr_perception import ncs_server as proto


def ssd_out(rows):
    out = np.zeros((1, 1, 10, 7), np.float32)
    out[0, 0, len(rows), 0] = -1          # fin de la lista
    for i, r in enumerate(rows):
        out[0, 0, i] = r
    return out


def test_parse_ssd_threshold_clip_and_end_marker():
    out = ssd_out([
        [0, 5, 0.9, 0.1, 0.2, 0.3, 0.4],      # bottle
        [0, 15, 0.1, 0.1, 0.1, 0.2, 0.2],     # bajo el umbral
        [0, 9, 0.8, -0.1, 0.5, 1.2, 0.9],     # se recorta a [0, 1]
        [0, 9, 0.8, 0.5, 0.5, 0.5, 0.6],      # caja degenerada
    ])
    out[0, 0, 6] = [0, 7, 0.99, 0.1, 0.1, 0.2, 0.2]   # después del fin: se ignora
    dets = proto.parse_ssd(out, 0.5)
    assert [d[0] for d in dets] == [5, 9]
    assert dets[1][2:] == [0.0, 0.5, 1.0, pytest.approx(0.9, rel=1e-6)]


def test_frame_and_json_roundtrip():
    a, b = socket.socketpair()
    try:
        img = (np.arange(30 * 40 * 3) % 251).astype(np.uint8).reshape(30, 40, 3)
        proto.send_frame(a, img)
        got = proto.recv_frame(b)
        assert got.shape == (30, 40, 3) and np.array_equal(got, img)
        proto.send_json(b, {'ok': True, 'dets': [[5, 0.9, 0.1, 0.2, 0.3, 0.4]]})
        assert proto.recv_json(a)['dets'][0][0] == 5
        a.sendall(b'XXXX' + b'\0' * 12)
        with pytest.raises(ValueError):
            proto.recv_frame(b)
    finally:
        a.close()
        b.close()


def test_labels_sidecar_and_voc_default():
    import tempfile
    d = tempfile.mkdtemp()
    model = os.path.join(d, 'piezas.xml')
    assert proto.load_labels('', model)[5] == 'bottle'          # sin archivo: VOC
    with open(os.path.join(d, 'piezas.labels'), 'w', encoding='utf-8') as f:
        f.write('background\npieza_a\n\npieza_b\n')
    assert proto.load_labels('', model) == ['background', 'pieza_a', 'pieza_b']


def test_to_pixels_and_classes():
    dets = dt.to_pixels([[1, 0.9, 0.25, 0.5, 0.75, 1.0], [7, 0.6, 0, 0, 0.1, 0.1],
                         [2, 0.3, 0, 0, 1, 1]], ['background', 'pieza_a'], 640, 360, 0.5)
    assert dets[0] == dt.Det('pieza_a', 0.9, 160.0, 180.0, 480.0, 360.0)
    assert dets[1].label == '7' and len(dets) == 2               # clase sin nombre
    assert dt.parse_classes(' bottle, cup ,') == {'bottle', 'cup'}
    assert dt.parse_classes('') is None


class FakeBackend:
    device, w, h = 'FAKE', 300, 300

    def __init__(self, fail=False):
        self.fail = fail
        self.shapes = []

    def infer(self, img):
        self.shapes.append(img.shape)
        if self.fail:
            raise RuntimeError('stick desconectado')
        return ssd_out([[0, 1, 0.95, 0.25, 0.5, 0.75, 1.0]])


def start_server(backend, max_clients=1):
    srv = proto.listen('127.0.0.1', 0)
    hello = {'model': 'fake.xml', 'device': backend.device, 'input': [300, 300],
             'labels': ['background', 'pieza_a']}
    result = {}
    th = threading.Thread(target=lambda: result.setdefault(
        'code', proto.serve(backend, srv, hello, 0.2, max_clients=max_clients)), daemon=True)
    th.start()
    return srv, th, result


def test_client_server_end_to_end():
    backend = FakeBackend()
    srv, th, result = start_server(backend)
    client = dt.NcsClient('127.0.0.1', srv.getsockname()[1], timeout=2.0)
    try:
        img = np.zeros((360, 640, 3), np.uint8)
        dets = client.detect(img, 0.5)
        dets = client.detect(img, 0.5)
        assert backend.shapes == [(300, 300, 3)] * 2           # el cliente redimensiona
        assert client.info['device'] == 'FAKE' and 'FAKE' in client.describe()
        assert dets == [dt.Det('pieza_a', pytest.approx(0.95, rel=1e-6), 160.0, 180.0,
                               480.0, 360.0)]
    finally:
        client.close()
        th.join(timeout=2.0)
        srv.close()
    assert result.get('code') == 0


def test_server_gives_up_after_repeated_errors():
    srv, th, result = start_server(FakeBackend(fail=True))
    client = dt.NcsClient('127.0.0.1', srv.getsockname()[1], timeout=2.0)
    img = np.zeros((300, 300, 3), np.uint8)
    try:
        for _ in range(proto.MAX_ERRORS):
            with pytest.raises(RuntimeError):
                client.detect(img, 0.5)
    finally:
        client.close()
        th.join(timeout=2.0)
        srv.close()
    assert result.get('code') == proto.EX_TEMPFAIL


def test_client_without_server_raises_oserror():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    client = dt.NcsClient('127.0.0.1', port, timeout=0.5)
    with pytest.raises(OSError):
        client.detect(np.zeros((10, 10, 3), np.uint8), 0.5)


def test_docker_command_flags():
    if not hasattr(os, 'getuid'):
        pytest.skip('solo Linux')
    from amr_perception import ncs_docker
    args = argparse.Namespace(name='amr_ncs', image='ncs1-openvino:2020.3.2', device='MYRIAD',
                              port=5555, threshold=0.2, labels='')
    cmd = ncs_docker.build_command(args, '/x/ncs_server.py', '/home/u/amr_models/m.xml')
    joined = ' '.join(cmd)
    assert '--device-cgroup-rule=c 189:* rwm' in cmd
    assert 'src=/dev/bus/usb,dst=/dev/bus/usb' in joined
    assert 'src=/home/u/amr_models,dst=/models,readonly' in joined
    assert cmd[-8:] == ['--model', '/models/m.xml', '--device', 'MYRIAD', '--port', '5555',
                        '--threshold', '0.2']


def test_horizontal_dir():
    v = g.horizontal_dir([0.1, 0.0, 0.6], [0.5, 0.3, 0.2])
    assert np.allclose(v, [0.8, 0.6, 0.0])
    assert np.allclose(g.horizontal_dir([0, 0, 1], [0, 0, 0]), 0.0)
