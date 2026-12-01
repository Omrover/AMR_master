"""Etiquetas Pascal VOC (makesense.ai / labelImg / CVAT) -> TFRecords de la Object Detection API.

    # revisar lo etiquetado (sin TensorFlow: corre en cualquier laptop)
    python3 voc_to_tfrecord.py --check --images dataset/images --annotations dataset/xml \
        --classes cilindro

    # convertir (en el contenedor de training/, TF 1.15)
    python3 voc_to_tfrecord.py --images /work/dataset/images --annotations /work/dataset/xml \
        --classes cilindro --out /work/data --negatives

Escribe en --out:
  train.record, val.record   (--val de las imágenes, al azar con semilla fija)
  label_map.pbtxt            ids 1..N en el orden de --classes (0 = fondo)
  piezas.labels              para ncs_server: línea 0 'background', línea i = clase i

Negativas (sin pieza, enseñan qué NO es pieza): las fotos cuyo nombre empieza con
--neg-prefix ("neg" por defecto) y no tienen XML, o un XML sin objetos. Una foto SIN
XML que no empieza con ese prefijo es un error (alguien se la saltó al etiquetar): la
conversión se detiene y --check la lista. Útil al juntar lo que etiquetaron varias
personas.
"""
import argparse
import collections
import hashlib
import io
import os
import random
import sys
import xml.etree.ElementTree as ET

IMG_EXT = ('.jpg', '.jpeg', '.png')


def parse_xml(path):
    root = ET.parse(path).getroot()
    size = root.find('size')
    ann = {'filename': root.findtext('filename', '') or '',
           'width': int(float(size.findtext('width', '0') or 0)) if size is not None else 0,
           'height': int(float(size.findtext('height', '0') or 0)) if size is not None else 0,
           'objects': []}
    for obj in root.findall('object'):
        bb = obj.find('bndbox')
        if bb is None:
            continue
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


def collect(args, classes):
    """Junta fotos y XML. Devuelve (items, informe) con items = [(imagen, anotación)]."""
    rep = {'errors': [], 'warnings': [], 'boxes': collections.Counter(), 'unknown': [],
           'tiny': [], 'neg': 0, 'empty_xml': 0, 'multi': 0}
    images = sorted(f for f in os.listdir(args.images) if f.lower().endswith(IMG_EXT))
    xmls = sorted(f for f in os.listdir(args.annotations) if f.endswith('.xml')) \
        if os.path.isdir(args.annotations) else []
    items, labeled = [], set()
    for x in xmls:
        path = os.path.join(args.annotations, x)
        try:
            ann = parse_xml(path)
        except ET.ParseError as e:
            rep['errors'].append('XML roto: %s (%s)' % (x, e))
            continue
        img = find_image(args.images, path, ann['filename'])
        if img is None:
            rep['errors'].append('XML sin foto: %s (filename=%s)' % (x, ann['filename']))
            continue
        labeled.add(os.path.basename(img))
        w, h = ann['width'], ann['height']
        if not ann['objects']:
            rep['empty_xml'] += 1
        if len(ann['objects']) > 1:
            rep['multi'] += 1
        for name, x0, y0, x1, y1 in ann['objects']:
            if name not in classes:
                rep['unknown'].append('%s: "%s"' % (x, name))
                continue
            rep['boxes'][name] += 1
            if x1 - x0 < 1 or y1 - y0 < 1:
                rep['errors'].append('caja vacía o invertida: %s' % x)
            elif w and h and (x0 < -2 or y0 < -2 or x1 > w + 2 or y1 > h + 2):
                rep['warnings'].append('caja fuera de la imagen (se recorta): %s' % x)
            if min(x1 - x0, y1 - y0) < args.min_px:
                rep['tiny'].append('%s (%.0fx%.0f px)' % (x, x1 - x0, y1 - y0))
        items.append((img, ann))
    for f in images:
        if f in labeled:
            continue
        if f.startswith(args.neg_prefix):
            rep['neg'] += 1
            if args.negatives:
                items.append((os.path.join(args.images, f),
                              {'width': 0, 'height': 0, 'objects': []}))
        else:
            rep['errors'].append('foto sin etiquetar: %s' % f)
    if rep['unknown']:
        rep['errors'].append('clases que no están en --classes: ' + ', '.join(rep['unknown'][:10]))
    rep['n_images'], rep['n_xml'] = len(images), len(xmls)
    return items, rep


def print_report(rep, classes):
    print('fotos: %d, XML: %d' % (rep['n_images'], rep['n_xml']))
    print('cajas por clase: %s' % {c: rep['boxes'][c] for c in classes})
    print('negativas: %d fotos con prefijo sin XML + %d XML sin objetos'
          % (rep['neg'], rep['empty_xml']))
    if rep['multi']:
        print('fotos con varias cajas: %d' % rep['multi'])
    if rep['tiny']:
        print('AVISO cajas chicas (< min-px), revisa si de verdad se ven: %d, p. ej. %s'
              % (len(rep['tiny']), '; '.join(rep['tiny'][:5])))
    for w in rep['warnings'][:20]:
        print('AVISO ' + w)
    for e in rep['errors'][:50]:
        print('ERROR ' + e)
    if len(rep['errors']) > 50:
        print('... y %d errores más' % (len(rep['errors']) - 50))
    print('OK' if not rep['errors'] else '%d errores' % len(rep['errors']))


def make_example(tf, img_path, ann, class_ids):
    with tf.gfile.GFile(img_path, 'rb') as f:
        data = f.read()
    w, h = ann['width'], ann['height']
    if not (w and h):
        from PIL import Image
        w, h = Image.open(io.BytesIO(data)).size
    x0s, y0s, x1s, y1s, texts, labels = [], [], [], [], [], []
    for name, x0, y0, x1, y1 in ann['objects']:
        if name not in class_ids:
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

    def feat(values, kind):
        if kind == 'int':
            return tf.train.Feature(int64_list=tf.train.Int64List(value=values))
        if kind == 'float':
            return tf.train.Feature(float_list=tf.train.FloatList(value=values))
        return tf.train.Feature(bytes_list=tf.train.BytesList(value=values))

    fmt = b'png' if img_path.lower().endswith('.png') else b'jpeg'
    name = os.path.basename(img_path).encode('utf8')
    return tf.train.Example(features=tf.train.Features(feature={
        'image/height': feat([h], 'int'),
        'image/width': feat([w], 'int'),
        'image/filename': feat([name], 'bytes'),
        'image/source_id': feat([name], 'bytes'),
        'image/key/sha256': feat([hashlib.sha256(data).hexdigest().encode('utf8')], 'bytes'),
        'image/encoded': feat([data], 'bytes'),
        'image/format': feat([fmt], 'bytes'),
        'image/object/bbox/xmin': feat(x0s, 'float'),
        'image/object/bbox/xmax': feat(x1s, 'float'),
        'image/object/bbox/ymin': feat(y0s, 'float'),
        'image/object/bbox/ymax': feat(y1s, 'float'),
        'image/object/class/text': feat(texts, 'bytes'),
        'image/object/class/label': feat(labels, 'int'),
    }))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--images', required=True)
    ap.add_argument('--annotations', required=True, help='carpeta con los .xml (VOC)')
    ap.add_argument('--classes', required=True, help='cilindro  (o a,b: orden = ids 1..N)')
    ap.add_argument('--out', default='', help='carpeta de salida (no hace falta con --check)')
    ap.add_argument('--check', action='store_true', help='solo revisar, sin TensorFlow')
    ap.add_argument('--val', type=float, default=0.15)
    ap.add_argument('--negatives', action='store_true',
                    help='incluir como negativas las fotos con --neg-prefix sin XML')
    ap.add_argument('--neg-prefix', default='neg')
    ap.add_argument('--min-px', type=float, default=12.0, help='avisar cajas más chicas')
    ap.add_argument('--force', action='store_true', help='convertir aunque haya errores')
    ap.add_argument('--labels-name', default='piezas.labels')
    args = ap.parse_args()

    classes = [c.strip() for c in args.classes.split(',') if c.strip()]
    items, rep = collect(args, classes)
    print_report(rep, classes)
    if args.check:
        sys.exit(1 if rep['errors'] else 0)
    if rep['errors'] and not args.force:
        sys.exit('Corrige los errores (o usa --force) antes de convertir.')
    if not args.out:
        sys.exit('Falta --out')

    import tensorflow as tf
    class_ids = {c: i + 1 for i, c in enumerate(classes)}
    random.Random(0).shuffle(items)
    n_val = max(1, int(round(len(items) * args.val)))
    os.makedirs(args.out, exist_ok=True)
    for split, part in (('val', items[:n_val]), ('train', items[n_val:])):
        n_obj = 0
        with tf.io.TFRecordWriter(os.path.join(args.out, split + '.record')) as w:
            for img, ann in part:
                w.write(make_example(tf, img, ann, class_ids).SerializeToString())
                n_obj += sum(1 for o in ann['objects'] if o[0] in class_ids)
        print('%s: %d imágenes, %d cajas' % (split, len(part), n_obj))
    with open(os.path.join(args.out, 'label_map.pbtxt'), 'w') as f:
        for c, i in class_ids.items():
            f.write("item {\n  id: %d\n  name: '%s'\n}\n" % (i, c))
    with open(os.path.join(args.out, args.labels_name), 'w') as f:
        f.write('\n'.join(['background'] + classes) + '\n')
    print('listo en', args.out, '(val = %d)' % n_val)


if __name__ == '__main__':
    main()
