"""Etiquetas Pascal VOC (labelImg / CVAT) -> TFRecords de TF Object Detection API.

    python3 voc_to_tfrecord.py --images /work/dataset/images --annotations /work/dataset/xml \
        --classes pieza_a,pieza_b --out /work/data

Escribe en --out:
  train.record, val.record   (--val de las imágenes, al azar con semilla fija)
  label_map.pbtxt            ids 1..N en el orden de --classes (0 = fondo)
  piezas.labels              para ncs_server: línea 0 'background', línea i = clase i

Imágenes con un XML sin objetos (o con --negatives, imágenes sin XML) entran como
negativas: le enseñan a la red qué NO es pieza. Corre en el contenedor de training/
(TF 1.15, Python 3.6).
"""
import argparse
import collections
import hashlib
import os
import random
import xml.etree.ElementTree as ET

import tensorflow as tf

IMG_EXT = ('.jpg', '.jpeg', '.png')


def parse_xml(path):
    root = ET.parse(path).getroot()
    size = root.find('size')
    ann = {'filename': root.findtext('filename', ''),
           'width': int(float(size.findtext('width', '0'))) if size is not None else 0,
           'height': int(float(size.findtext('height', '0'))) if size is not None else 0,
           'objects': []}
    for obj in root.findall('object'):
        bb = obj.find('bndbox')
        ann['objects'].append((obj.findtext('name', '').strip(),
                               *(float(bb.findtext(k)) for k in ('xmin', 'ymin', 'xmax', 'ymax'))))
    return ann


def find_image(images, xml_path, filename):
    stem = os.path.splitext(os.path.basename(xml_path))[0]
    for cand in [filename] + [stem + e for e in IMG_EXT]:
        p = os.path.join(images, os.path.basename(cand))
        if cand and os.path.isfile(p):
            return p
    return None


def feats(values, kind):
    if kind == 'int':
        return tf.train.Feature(int64_list=tf.train.Int64List(value=values))
    if kind == 'float':
        return tf.train.Feature(float_list=tf.train.FloatList(value=values))
    return tf.train.Feature(bytes_list=tf.train.BytesList(value=values))


def make_example(img_path, ann, class_ids, counts):
    with tf.gfile.GFile(img_path, 'rb') as f:
        data = f.read()
    w, h = ann['width'], ann['height']
    if not (w and h):
        from PIL import Image
        import io
        w, h = Image.open(io.BytesIO(data)).size
    x0s, y0s, x1s, y1s, texts, labels = [], [], [], [], [], []
    for name, x0, y0, x1, y1 in ann['objects']:
        if name not in class_ids:
            counts['?' + name] += 1
            continue
        x0, x1 = sorted((min(max(x0 / w, 0.0), 1.0), min(max(x1 / w, 0.0), 1.0)))
        y0, y1 = sorted((min(max(y0 / h, 0.0), 1.0), min(max(y1 / h, 0.0), 1.0)))
        if x1 - x0 < 1e-3 or y1 - y0 < 1e-3:
            continue
        x0s.append(x0)
        y0s.append(y0)
        x1s.append(x1)
        y1s.append(y1)
        texts.append(name.encode('utf8'))
        labels.append(class_ids[name])
        counts[name] += 1
    fmt = b'png' if img_path.lower().endswith('.png') else b'jpeg'
    name = os.path.basename(img_path).encode('utf8')
    return tf.train.Example(features=tf.train.Features(feature={
        'image/height': feats([h], 'int'),
        'image/width': feats([w], 'int'),
        'image/filename': feats([name], 'bytes'),
        'image/source_id': feats([name], 'bytes'),
        'image/key/sha256': feats([hashlib.sha256(data).hexdigest().encode('utf8')], 'bytes'),
        'image/encoded': feats([data], 'bytes'),
        'image/format': feats([fmt], 'bytes'),
        'image/object/bbox/xmin': feats(x0s, 'float'),
        'image/object/bbox/xmax': feats(x1s, 'float'),
        'image/object/bbox/ymin': feats(y0s, 'float'),
        'image/object/bbox/ymax': feats(y1s, 'float'),
        'image/object/class/text': feats(texts, 'bytes'),
        'image/object/class/label': feats(labels, 'int'),
    })), bool(labels)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--images', required=True)
    ap.add_argument('--annotations', required=True, help='carpeta con los .xml (VOC)')
    ap.add_argument('--classes', required=True, help='pieza_a,pieza_b (orden = ids 1..N)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--val', type=float, default=0.15)
    ap.add_argument('--negatives', action='store_true',
                    help='incluir imágenes sin XML como negativas')
    ap.add_argument('--labels-name', default='piezas.labels')
    args = ap.parse_args()

    classes = [c.strip() for c in args.classes.split(',') if c.strip()]
    class_ids = {c: i + 1 for i, c in enumerate(classes)}
    items = []
    for xml in sorted(f for f in os.listdir(args.annotations) if f.endswith('.xml')):
        path = os.path.join(args.annotations, xml)
        ann = parse_xml(path)
        img = find_image(args.images, path, ann['filename'])
        if img is None:
            print('sin imagen para', xml)
            continue
        items.append((img, ann))
    if args.negatives:
        have = {os.path.basename(i) for i, _ in items}
        for f in sorted(os.listdir(args.images)):
            if f.lower().endswith(IMG_EXT) and f not in have:
                items.append((os.path.join(args.images, f),
                              {'width': 0, 'height': 0, 'objects': []}))
    random.Random(0).shuffle(items)
    n_val = max(1, int(round(len(items) * args.val)))
    os.makedirs(args.out, exist_ok=True)
    for split, part in (('val', items[:n_val]), ('train', items[n_val:])):
        counts = collections.Counter()
        empty = 0
        with tf.io.TFRecordWriter(os.path.join(args.out, split + '.record')) as w:
            for img, ann in part:
                ex, has = make_example(img, ann, class_ids, counts)
                w.write(ex.SerializeToString())
                empty += not has
        unknown = {k[1:]: v for k, v in counts.items() if k.startswith('?')}
        print('%s: %d imágenes (%d negativas), objetos %s%s' % (
            split, len(part), empty, {c: counts[c] for c in classes},
            ', clases ignoradas %s' % unknown if unknown else ''))
    with open(os.path.join(args.out, 'label_map.pbtxt'), 'w') as f:
        for c, i in class_ids.items():
            f.write("item {\n  id: %d\n  name: '%s'\n}\n" % (i, c))
    with open(os.path.join(args.out, args.labels_name), 'w') as f:
        f.write('\n'.join(['background'] + classes) + '\n')
    print('listo en', args.out, '(val = %d)' % n_val)


if __name__ == '__main__':
    main()
