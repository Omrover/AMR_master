"""Prueba el modelo exportado (frozen_inference_graph.pb) antes de convertirlo a IR.

    python3 check_model.py --model /work/export/frozen_inference_graph.pb \
        --images /work/dataset/images --annotations /work/dataset/xml \
        --labels /work/data/piezas.labels --out /work/check --limit 60

Dibuja las cajas en --out y, si hay anotaciones, reporta por clase el recall (cajas
reales encontradas con IoU >= 0.5 y score >= --threshold) y las detecciones falsas
por imagen. Úsalo con imágenes que NO entraron al entrenamiento (las de val, o una
sesión nueva de capture_dataset) para saber si la red generaliza.
"""
import argparse
import collections
import os
import xml.etree.ElementTree as ET

import numpy as np
import tensorflow as tf
from PIL import Image, ImageDraw


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def gt_boxes(xml_path):
    if not os.path.isfile(xml_path):
        return None
    root = ET.parse(xml_path).getroot()
    out = []
    for obj in root.findall('object'):
        bb = obj.find('bndbox')
        out.append((obj.findtext('name').strip(),
                    [float(bb.findtext(k)) for k in ('xmin', 'ymin', 'xmax', 'ymax')]))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', required=True)
    ap.add_argument('--images', required=True)
    ap.add_argument('--annotations', default='')
    ap.add_argument('--labels', required=True, help='piezas.labels (línea 0 = background)')
    ap.add_argument('--out', default='/work/check')
    ap.add_argument('--threshold', type=float, default=0.5)
    ap.add_argument('--limit', type=int, default=0)
    args = ap.parse_args()

    labels = [line.strip() for line in open(args.labels) if line.strip()]
    graph = tf.Graph()
    with graph.as_default():
        gd = tf.GraphDef()
        with tf.gfile.GFile(args.model, 'rb') as f:
            gd.ParseFromString(f.read())
        tf.import_graph_def(gd, name='')
    sess = tf.Session(graph=graph)
    names = ['detection_boxes:0', 'detection_scores:0', 'detection_classes:0',
             'num_detections:0']
    files = sorted(f for f in os.listdir(args.images)
                   if f.lower().endswith(('.jpg', '.jpeg', '.png')))
    if args.limit:
        files = files[:args.limit]
    os.makedirs(args.out, exist_ok=True)
    found, total, false_pos, n_img = collections.Counter(), collections.Counter(), 0, 0
    for name in files:
        img = Image.open(os.path.join(args.images, name)).convert('RGB')
        w, h = img.size
        boxes, scores, classes, num = sess.run(
            names, {'image_tensor:0': np.asarray(img)[np.newaxis]})
        dets = []
        for i in range(int(num[0])):
            if scores[0, i] < args.threshold:
                continue
            y0, x0, y1, x1 = boxes[0, i]
            cls = int(classes[0, i])
            label = labels[cls] if cls < len(labels) else str(cls)
            dets.append((label, float(scores[0, i]), [x0 * w, y0 * h, x1 * w, y1 * h]))
        draw = ImageDraw.Draw(img)
        for label, score, b in dets:
            draw.rectangle(b, outline=(0, 255, 0), width=3)
            draw.text((b[0] + 3, b[1] + 3), '%s %.2f' % (label, score), fill=(0, 255, 0))
        img.save(os.path.join(args.out, name))
        gts = gt_boxes(os.path.join(args.annotations, os.path.splitext(name)[0] + '.xml')) \
            if args.annotations else None
        if gts is None:
            continue
        n_img += 1
        used = set()
        for label, b in gts:
            total[label] += 1
            for j, (dl, _, db) in enumerate(dets):
                if j not in used and dl == label and iou(b, db) >= 0.5:
                    used.add(j)
                    found[label] += 1
                    break
        false_pos += len(dets) - len(used)
    print('imágenes dibujadas en', args.out)
    if n_img:
        for label in sorted(total):
            print('  %-15s recall %.0f%% (%d/%d)' % (label, 100.0 * found[label] / total[label],
                                                    found[label], total[label]))
        print('  detecciones falsas: %.2f por imagen (%d imágenes)' % (false_pos / n_img, n_img))


if __name__ == '__main__':
    main()
