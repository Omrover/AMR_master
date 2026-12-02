"""pipeline.config para afinar ssd_mobilenet_v2_coco con las piezas.

    python3 make_config.py --data /work/data --checkpoint /work/pretrained/model.ckpt \
        --out /work/pipeline.config --steps 2000 --batch 8

OJO: --out fuera de train_dir. legacy/train.py copia el config a
train_dir/pipeline.config y, si es el mismo archivo, lo deja en 0 bytes.

Parte del config de ejemplo de la Object Detection API (samples/configs/
ssd_mobilenet_v2_coco.config, el que corresponde al checkpoint de COCO) y cambia solo:
num_classes, batch_size, num_steps, el checkpoint, los TFRecords y el label map.
Falla si alguno no está, para no entrenar con un config a medias.
"""
import argparse
import os
import re

SAMPLE = '/models/research/object_detection/samples/configs/ssd_mobilenet_v2_coco.config'


def sub(pattern, repl, text, what, count=1):
    """re.subn con reemplazo literal (str) o función; falla si no encuentra nada."""
    fn = repl if callable(repl) else (lambda m: repl)
    new, n = re.subn(pattern, fn, text, count=count)
    if n == 0:
        raise SystemExit('no encontré %s en el config de ejemplo' % what)
    return new


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', required=True, help='carpeta de voc_to_tfrecord.py')
    ap.add_argument('--checkpoint', required=True, help='.../model.ckpt del modelo de COCO')
    ap.add_argument('--out', required=True)
    ap.add_argument('--steps', type=int, default=4000)
    ap.add_argument('--batch', type=int, default=8)
    ap.add_argument('--sample', default=SAMPLE)
    args = ap.parse_args()

    labels = os.path.join(args.data, 'label_map.pbtxt')
    n_classes = len(re.findall(r'^\s*id:\s*\d+', open(labels).read(), re.M))
    text = open(args.sample).read()
    text = sub(r'num_classes:\s*\d+', 'num_classes: %d' % n_classes, text, 'num_classes')
    text = sub(r'(train_config:\s*\{\s*batch_size:\s*)\d+',
               lambda m: m.group(1) + str(args.batch), text, 'batch_size')
    text = sub(r'num_steps:\s*\d+', 'num_steps: %d' % args.steps, text, 'num_steps')
    text = sub(r'fine_tune_checkpoint:\s*"[^"]*"',
               'fine_tune_checkpoint: "%s"' % args.checkpoint, text, 'fine_tune_checkpoint')
    text = sub(r'input_path:\s*"[^"]*"',
               'input_path: "%s"' % os.path.join(args.data, 'train.record'), text,
               'input_path de train')
    text = sub(r'input_path:\s*"PATH_TO_BE_CONFIGURED[^"]*"',
               'input_path: "%s"' % os.path.join(args.data, 'val.record'), text,
               'input_path de eval')
    text = sub(r'label_map_path:\s*"[^"]*"', 'label_map_path: "%s"' % labels, text,
               'label_map_path', count=0)
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        f.write(text)
    print('%s: %d clases, batch %d, %d pasos' % (args.out, n_classes, args.batch, args.steps))


if __name__ == '__main__':
    main()
