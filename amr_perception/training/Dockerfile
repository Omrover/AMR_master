# Entrenamiento de SSD-MobileNet v2 para la NCS1: TensorFlow 1.15 + Object Detection API
# (v1.13.0, de la época de OpenVINO 2020.3) + dependencias del Model Optimizer 2020.3,
# que se monta desde la carpeta del lab (intel-ncs-legacy-lab/ncs1/converter).
#
#   sudo docker build -t amr-ssd-train:tf1.15 ~/amr_ws/src/AMR_master/amr_perception/training
#
# Python 3.6 (Ubuntu 18.04). CPU; en una máquina con GPU NVIDIA reciente usar en su lugar
# FROM nvcr.io/nvidia/tensorflow:23.03-tf1-py3 (TF 1.15 compilado para GPUs nuevas).
FROM tensorflow/tensorflow:1.15.5-py3

RUN apt-get update && apt-get install -y --no-install-recommends git protobuf-compiler \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m pip install --no-cache-dir 'contextlib2==0.6.0.post1' 'lxml==4.6.5' \
    'pillow==8.4.0' 'matplotlib==3.3.4' 'networkx==2.5' 'defusedxml==0.6.0'
RUN git clone --depth 1 --branch v1.13.0 https://github.com/tensorflow/models.git /models \
    && cd /models/research && protoc object_detection/protos/*.proto --python_out=.
ENV PYTHONPATH=/models/research:/models/research/slim
WORKDIR /work
CMD ["bash"]
