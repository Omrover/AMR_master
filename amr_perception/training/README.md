# Entrenar el detector de piezas para la NCS1

SSD-MobileNet v2 afinado desde el modelo de COCO con TensorFlow 1.15 + Object Detection
API, convertido a IR FP16 con el Model Optimizer **2020.3**. Es la única cadena que
termina corriendo en la NCS1: OpenVINO 2020.3 es la última versión que soporta el
Myriad 2, y su Model Optimizer solo convierte detectores de la API de **TF1**.

```
capture_dataset ─► etiquetar (VOC) ─► voc_to_tfrecord ─► make_config ─► train.py
   ─► export_inference_graph ─► check_model ─► mo_tf.py (IR FP16) ─► ~/amr_models
   ─► ncs_server_docker --device CPU ─► --device MYRIAD ─► detector classes:=...
```

| Archivo | Qué hace |
|---|---|
| `Dockerfile` | TF 1.15.5 (Python 3.6) + Object Detection API v1.13.0 + dependencias del Model Optimizer |
| `voc_to_tfrecord.py` | XML VOC (makesense.ai/labelImg/CVAT) → `train.record`, `val.record`, `label_map.pbtxt`, `piezas.labels`. Con `--check` revisa lo etiquetado sin TensorFlow |
| `make_config.py` | `pipeline.config` desde el ejemplo `ssd_mobilenet_v2_coco.config` de la API |
| `show_loss.py` | Pérdida y pasos/s del entrenamiento leyendo los eventos de TensorBoard (sin TF ni sudo) |
| `check_model.py` | Corre el `.pb` exportado sobre imágenes que no se usaron para entrenar: cajas dibujadas, recall por clase y falsas detecciones |

Nada de esto se probó de punta a punta todavía (no había dataset). Los scripts sí
están revisados contra la API v1.13.0 y el Model Optimizer 2020.3 que hay en la NUC.

## Tiempos esperados

| Paso | Tiempo |
|---|---|
| Captura (E1) | 30–45 min para ~300 imágenes |
| Etiquetado (E2) | ~10 s por imagen → ~1 h para 300 |
| Imagen de Docker (E3, una vez) | ~10 min (descarga ~1.5 GB) |
| Entrenamiento (E6) en la NUC (i3, 4 hilos, CPU) | ~2–4 s por paso con batch 8 → 3000 pasos ≈ 2–3 h. Déjalo corriendo de noche |
| Exportar + convertir + probar (E7–E10) | 15 min |

## Carpetas

```bash
mkdir -p ~/amr_train/{dataset/images,dataset/xml,data,pretrained,train,export,ir,check}
T=~/amr_train
C=~/amr_ws/src/AMR_master/amr_perception/training
MO=~/repos/intel-ncs-legacy-lab/ncs1/converter/model_optimizer
# Entrar al contenedor (todos los pasos E4–E9 van dentro de él):
sudo docker run --rm -it --user $(id -u):$(id -g) -e HOME=/tmp \
    -v $T:/work -v $C:/code:ro -v $MO:/mo:ro amr-ssd-train:tf1.15 bash
```

## E0. Clases

Nombres en minúsculas, sin espacios ni acentos: `pieza_a`, `pieza_b`. Ese nombre es el
`class_id` que publica el detector y el `target_class` de `detect_object`.

## E1. Captura (robot y cámara encendidos)

```bash
ros2 launch amr_perception camera.launch.py
ros2 run amr_perception capture_dataset --key --out ~/amr_train/dataset/images --prefix cil --count 150
ros2 run amr_perception capture_dataset --key --out ~/amr_train/dataset/images --prefix neg --count 30
```
`--key`: una foto por tecla (espacio), `q` termina. Las negativas llevan el prefijo **`neg`**:
así una foto sin XML se distingue de una que alguien olvidó etiquetar.

- **Desde donde las va a ver el robot:** brazo en `scan` y robot frente a la mesa, a la
  distancia de trabajo. Muévete alrededor: mueve el robot ±20 cm, gira la pieza, cámbiala
  de lugar en la mesa, cambia la luz.
- **Variedad:** distancias de 25–60 cm, la pieza en el centro y en las orillas de la
  imagen, de pie y acostada, varias piezas juntas y parcialmente tapadas.
- **Negativas (~10 %, prefijo `neg`):** la mesa vacía y objetos parecidos que NO son la
  pieza (latas, botellas). Bajan las detecciones falsas.
- **Cerca, como la va a ver el robot:** la mayoría con la pieza a 30–60 cm, en el tercio
  inferior de la imagen (la zona de agarre vista desde `scan`). Fotos con la pieza muy lejos
  (menos de ~15 px) estorban: bórralas.
- **Una sesión aparte para probar** (`--prefix test --out ~/amr_train/test_images`), en
  otro momento o con otra luz. No se etiqueta para entrenar: es la prueba honesta (E8).
- Cuántas: **150–300 por clase** para empezar.

## E2. Etiquetado (formato Pascal VOC)

**makesense.ai** (en el navegador; las fotos no salen de la laptop) o **CVAT** (exportar
"PASCAL VOC 1.1"). labelImg falla al dibujar con Python 3.10+.

**Reglas (iguales para todos si se reparte entre varias personas):**
- Nombre de la clase exacto: `cilindro` (minúsculas, sin acentos).
- Caja **ajustada** a lo visible de la pieza (incluida su tapa), sin sombra ni reflejo.
- **Todas** las piezas visibles, también las tapadas o cortadas por el borde si se ve más
  de la mitad (la caja, solo a lo visible).
- Nada más lleva caja (marcas del piso, cinta, latas).
- Las fotos `neg_*` no llevan caja. Ninguna otra foto se salta.

**Repartir entre N personas** (en la NUC; por turnos, así cada quien recibe de todas las
sesiones):
```bash
cd ~/amr_train/dataset && N=4 && i=0 && for f in images/*.jpg; do d=parts/p$((i % N + 1));     mkdir -p $d && cp "$f" $d/ && i=$((i + 1)); done && ls parts/*/ | head
```
Cada quien carga su `parts/pK` en makesense.ai, etiqueta y exporta "Actions → Export
Annotations → VOC XML". Antes, que todos etiqueten las mismas 5 fotos y comparen: así se
alinean los criterios.

**Juntar y revisar:** todos los XML en `~/amr_train/dataset/xml/` y luego, en la NUC o en
cualquier laptop con Python:
```bash
python3 voc_to_tfrecord.py --check --images ~/amr_train/dataset/images     --annotations ~/amr_train/dataset/xml --classes cilindro
```
**Pasa si dice `OK`.** Marca las fotos sin etiquetar (alguien se las saltó), las clases mal
escritas, los XML sin foto y las cajas chicas o fuera de la imagen.

## E3. Imagen de Docker y modelo base (una vez)

```bash
sudo docker build -t amr-ssd-train:tf1.15 $C
cd ~/amr_train/pretrained
wget http://download.tensorflow.org/models/object_detection/ssd_mobilenet_v2_coco_2018_03_29.tar.gz
tar xzf ssd_mobilenet_v2_coco_2018_03_29.tar.gz
```

## E4. TFRecords (en el contenedor)

```bash
python3 /code/voc_to_tfrecord.py --images /work/dataset/images --annotations /work/dataset/xml \
    --classes cilindro --out /work/data --negatives
```

**Esperado:** el mismo informe de `--check` con `OK` y luego `train: N imágenes, M cajas` y
lo mismo para val. Si hay errores no convierte (corrígelos; `--force` los ignora).

## E5. Config

```bash
python3 /code/make_config.py --data /work/data \
    --checkpoint /work/pretrained/ssd_mobilenet_v2_coco_2018_03_29/model.ckpt \
    --out /work/pipeline.config --steps 2000 --batch 8
```

**El config va fuera de `/work/train`:** `legacy/train.py` lo copia a
`train_dir/pipeline.config` y, si es el mismo archivo, lo deja en 0 bytes. El entrenamiento
no se entera (ya lo leyó), pero la exportación (E7) sí. Si te pasó, vuelve a correr
`make_config.py` con `--out /work/pipeline.config`: sale el mismo config.

## E6. Entrenar

```bash
python3 /models/research/object_detection/legacy/train.py --logtostderr \
    --train_dir=/work/train --pipeline_config_path=/work/pipeline.config
```

- Imprime `global step N: loss = X`. La pérdida empieza en ~10–15 y debe bajar a ~1–3.
  Guarda un checkpoint cada 10 min (`/work/train/model.ckpt-N`). Puedes cortar con
  Ctrl+C en cualquier momento y exportar el último.
- **Si se queda sin memoria** (el proceso muere sin error): `--batch 4` en E5.
- **Si la pérdida no baja de ~5 tras 1000 pasos:** revisa las etiquetas
  (`check_model.py` sobre imágenes de entrenamiento debe dibujar cajas razonables).

## E7. Exportar

```bash
CKPT=$(ls /work/train/model.ckpt-*.index | sort -t- -k2 -n | tail -1); CKPT=${CKPT%.index}
python3 /models/research/object_detection/export_inference_graph.py --input_type image_tensor \
    --pipeline_config_path /work/pipeline.config --trained_checkpoint_prefix $CKPT \
    --output_directory /work/export
```

## E8. Probar el modelo antes de convertirlo

```bash
python3 /code/check_model.py --model /work/export/frozen_inference_graph.pb \
    --images /work/test_images --labels /work/data/piezas.labels --out /work/check
```

Para medir el recall, etiqueta también la sesión de prueba y pasa `--annotations`.
**Pasa si:** recall ≥ 90 % por clase con score ≥ 0.5 y menos de 0.1 detecciones falsas
por imagen. Si no, más imágenes de los casos que falla (mira `check/`) y reentrena.

## E9. Convertir a IR FP16 (Model Optimizer 2020.3)

```bash
python3 /mo/mo_tf.py --input_model /work/export/frozen_inference_graph.pb \
    --transformations_config /mo/extensions/front/tf/ssd_v2_support.json \
    --tensorflow_object_detection_api_pipeline_config /work/export/pipeline.config \
    --reverse_input_channels --data_type FP16 --input_shape [1,300,300,3] \
    --model_name piezas --output_dir /work/ir
cp /work/data/piezas.labels /work/ir/
```

- `--reverse_input_channels`: la red se entrenó en RGB y el detector le manda BGR.
- La normalización de la entrada queda dentro del IR: el servidor le pasa la imagen tal cual.
- **Si el Model Optimizer falla en el reemplazo de `Postprocessor`:** prueba con
  `ssd_support_api_v1.14.json` en lugar de `ssd_v2_support.json`.

## E11. Si quedan detecciones falsas: negativas difíciles y más pasos

Primero lo barato:
- **Umbral:** con `check_model.py --threshold 0.9`, el cilindro suele salir arriba de 0.95 y
  las falsas abajo.
- **Filtro por tamaño:** `size_min`/`size_max` del `object_localizer` en `perception.yaml`.

Si la red misma tiene que bajar las falsas (criterio E8, < 0.1 por foto):
1. **Fotos sin cilindro de lo que confunde** (cajas de cartón, piernas, muebles), con prefijo
   `neg`:
   ```bash
   ros2 run amr_perception capture_dataset --key --out ~/amr_train/dataset/images --prefix neg_dificil --count 40
   ```
2. **TFRecords otra vez** (los XML pueden estar en `dataset/` o en `dataset/xml/`):
   ```bash
   $RUN python3 /code/voc_to_tfrecord.py --images /work/dataset/images --annotations /work/dataset        --classes cilindro --out /work/data --negatives
   $RUN python3 /code/make_config.py --data /work/data        --checkpoint /work/pretrained/ssd_mobilenet_v2_coco_2018_03_29/model.ckpt        --out /work/pipeline.config --steps 3000 --batch 8
   ```
3. **Seguir entrenando:** el mismo comando de E6, con el mismo `train_dir`. Retoma solo desde
   el último checkpoint (`model.ckpt-2000`) y sigue hasta el paso 3000, ~50 min.
4. **E7–E8 otra vez** con `model.ckpt-3000`.

## E10. Desplegar y probar (fuera del contenedor)

```bash
cp ~/amr_train/ir/piezas.{xml,bin,labels} ~/amr_models/
ros2 run amr_perception ncs_server_docker --model ~/amr_models/piezas.xml --device CPU   # 1º
ros2 run amr_perception ncs_server_docker --model ~/amr_models/piezas.xml               # NCS1
ros2 launch amr_perception perception.launch.py source:=detections
```

En `rqt_image_view` → `/detector/debug_image`: cajas sobre las piezas. Para quedarte solo con
las piezas, pon `classes: 'pieza_a,pieza_b'` en el bloque `detector` de `perception.yaml`.
**Si en CPU detecta y en MYRIAD no** (o con scores muy distintos), la conversión FP16
perdió precisión: reporta el caso; casi nunca pasa con SSD-MobileNet.
