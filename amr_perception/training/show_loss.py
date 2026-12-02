"""Pérdida del entrenamiento sin TensorFlow ni sudo: lee los events.out.tfevents.* de train_dir.

    python3 show_loss.py ~/amr_train/train

Imprime los últimos valores de las pérdidas (TotalLoss, clasificación, localización) y de
global_step/sec. Los resúmenes salen cada ~2 min. La pérdida total empieza en ~10 y debe
bajar a ~1-3; si se queda arriba de ~5 tras 1000 pasos, revisa las etiquetas.
"""
import glob
import os
import struct
import sys


def varint(b, i):
    shift = v = 0
    while True:
        c = b[i]
        i += 1
        v |= (c & 0x7F) << shift
        if c < 0x80:
            return v, i
        shift += 7


def fields(b):
    i = 0
    while i < len(b):
        key, i = varint(b, i)
        num, wt = key >> 3, key & 7
        if wt == 0:
            v, i = varint(b, i)
        elif wt == 1:
            v = b[i:i + 8]
            i += 8
        elif wt == 2:
            n, i = varint(b, i)
            v = b[i:i + n]
            i += n
        elif wt == 5:
            v = b[i:i + 4]
            i += 4
        else:
            return
        yield num, wt, v


def records(path):
    with open(path, 'rb') as f:
        while True:
            head = f.read(12)
            if len(head) < 12:
                return
            (n,) = struct.unpack('<Q', head[:8])
            data = f.read(n)
            f.read(4)
            if len(data) < n:
                return
            yield data


def scalars(path):
    for rec in records(path):
        step, summary = 0, None
        for num, wt, v in fields(rec):
            if num == 2 and wt == 0:
                step = v
            elif num == 5 and wt == 2:
                summary = v
        if summary is None:
            continue
        for num, wt, val in fields(summary):
            if num != 1 or wt != 2:
                continue
            tag, simple = None, None
            for n2, w2, v2 in fields(val):
                if n2 == 1 and w2 == 2:
                    tag = v2.decode('utf-8', 'replace')
                elif n2 == 2 and w2 == 5:
                    simple = struct.unpack('<f', v2)[0]
            if tag is not None and simple is not None:
                yield step, tag, simple


d = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/amr_train/train')
files = sorted(glob.glob(os.path.join(d, 'events.out.tfevents.*')))
series = {}
for f in files:
    for step, tag, v in scalars(f):
        series.setdefault(tag, []).append((step, v))
for tag in sorted(series):
    if 'Loss' in tag or 'loss' in tag or 'global_step' in tag:
        pts = series[tag]
        tail = ', '.join(f'{s}:{v:.3f}' for s, v in pts[-6:])
        print(f'{tag} ({len(pts)} puntos): {tail}')
if not series:
    print('todavía sin escalares (el primer resumen sale a los ~2 min)')
