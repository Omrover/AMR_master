"""Arranca ncs_server dentro del contenedor de la NCS1 (OpenVINO 2020.3).

    ros2 run amr_perception ncs_server_docker                        # MobileNet-SSD VOC
    ros2 run amr_perception ncs_server_docker --model ~/amr_models/piezas.xml
    ros2 run amr_perception ncs_server_docker --device CPU           # sin stick
    ros2 run amr_perception ncs_server_docker --dry-run              # solo imprime

Usa los flags de USB del laboratorio (intel-ncs-legacy-lab/ncs1/run.sh): permiso de
cgroup a los dispositivos USB (major 189), /dev/bus/usb y /run/udev montados (el stick
cambia de id USB al cargarle el firmware, 03e7:2150 -> 03e7:f63b) y el grupo plugdev.
Si la NCS1 no inicializa (salida 75) resetea su USB con reset-ncs1-usb.py y reintenta
una vez, como live.sh. Pide sudo para docker si el usuario no está en el grupo docker.

Monta solo ncs_server.py y la carpeta del modelo, de solo lectura. Ctrl+C lo detiene
y libera el stick (docker reenvía la señal al servidor).
"""
import argparse
import os
import shlex
import subprocess
import sys

from amr_perception import ncs_server

IMAGE = 'ncs1-openvino:2020.3.2'
LAB = '~/repos/intel-ncs-legacy-lab'
OV_LIBS = ':'.join('/opt/intel/openvino/deployment_tools/' + p for p in (
    'ngraph/lib', 'inference_engine/lib/intel64',
    'inference_engine/external/tbb/lib'))


def docker_prefix():
    return [] if os.access('/var/run/docker.sock', os.W_OK) else ['sudo']


def build_command(args, server_py, model):
    model_dir, model_file = os.path.split(model)
    try:
        import grp   # solo Linux
        plugdev = str(grp.getgrnam('plugdev').gr_gid)
    except (ImportError, KeyError):
        plugdev = None
    cmd = docker_prefix() + [
        'docker', 'run', '--rm', '-i', '--init', '--name', args.name, '--network=host',
        '--user', f'{os.getuid()}:{os.getgid()}',
        '--cap-drop=ALL', '--security-opt=no-new-privileges',
        '--device-cgroup-rule=c 189:* rwm',
        '--mount', 'type=bind,src=/dev/bus/usb,dst=/dev/bus/usb',
        '--mount', 'type=bind,src=/run/udev,dst=/run/udev,readonly',
        '--mount', f'type=bind,src={server_py},dst=/amr/ncs_server.py,readonly',
        '--mount', f'type=bind,src={model_dir},dst=/models,readonly',
        '-e', 'LD_LIBRARY_PATH=' + OV_LIBS,
        # stdout del contenedor en ASCII: un acento en el log tumbaba el servidor (3 dic)
        '-e', 'PYTHONIOENCODING=utf-8',
        '-e', 'PYTHONPATH=/opt/intel/openvino/python/python3.6',
    ]
    if plugdev:
        cmd[cmd.index('--cap-drop=ALL'):cmd.index('--cap-drop=ALL')] = ['--group-add', plugdev]
    cmd += [args.image, 'python3', '-u', '/amr/ncs_server.py',
            '--model', '/models/' + model_file, '--device', args.device,
            '--port', str(args.port), '--threshold', str(args.threshold)]
    if args.labels:
        cmd += ['--labels', '/models/' + os.path.basename(args.labels)]
    return cmd


def run(cmd, name):
    """Corre docker y, con Ctrl+C, ESPERA a que el servidor libere el stick.

    La terminal manda SIGINT a docker (o a sudo, que lo reenvía) y docker se lo pasa al
    servidor. Matar el cliente de docker aquí dejaría el contenedor con el stick tomado.
    """
    proc = subprocess.Popen(cmd)
    stopping = False
    while True:
        try:
            return proc.wait(timeout=15.0 if stopping else None)
        except KeyboardInterrupt:
            if not stopping:
                print('\nDeteniendo: espera a que el servidor libere la NCS1...', flush=True)
                stopping = True
        except subprocess.TimeoutExpired:
            subprocess.call(docker_prefix() + ['docker', 'stop', '-t', '5', name])
            stopping = False


def default_model():
    for path in ('~/amr_models/mobilenet-ssd.xml', '~/ncs1/work/models/mobilenet-ssd.xml',
                 LAB + '/ncs1/work/models/mobilenet-ssd.xml'):
        if os.path.isfile(os.path.expanduser(path)):
            return path
    return '~/amr_models/mobilenet-ssd.xml'


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', default=default_model(), help='.xml del IR FP16')
    ap.add_argument('--labels', default='',
                    help='archivo de clases, en la MISMA carpeta que el modelo '
                         '(por defecto <modelo>.labels o VOC)')
    ap.add_argument('--device', default='MYRIAD', choices=['MYRIAD', 'CPU'])
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--threshold', type=float, default=0.2)
    ap.add_argument('--image', default=IMAGE)
    ap.add_argument('--name', default='amr_ncs', help='nombre del contenedor')
    ap.add_argument('--reset-script', default=LAB + '/scripts/reset-ncs1-usb.py')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    model = os.path.realpath(os.path.expanduser(args.model))
    if not (os.path.isfile(model) and os.path.isfile(os.path.splitext(model)[0] + '.bin')):
        sys.exit(f'No encuentro {model} y su .bin. Copia el IR (FP16) a ~/amr_models/.')
    if args.labels and os.path.dirname(os.path.realpath(os.path.expanduser(args.labels))) \
            != os.path.dirname(model):
        sys.exit('--labels tiene que estar en la misma carpeta que el modelo')
    server_py = os.path.realpath(ncs_server.__file__)
    cmd = build_command(args, server_py, model)
    print('$ ' + ' '.join(shlex.quote(c) for c in cmd), flush=True)
    if args.dry_run:
        return
    reset = os.path.expanduser(args.reset_script)
    for attempt in (1, 2):
        code = run(cmd, args.name)
        if code != ncs_server.EX_TEMPFAIL or args.device != 'MYRIAD' or attempt == 2:
            break
        print('La NCS1 no inicializó. Reseteo su USB y reintento una vez...', flush=True)
        if not os.path.isfile(reset) or subprocess.call(['sudo', 'python3', reset]) != 0:
            print('No se pudo resetear: desconecta y reconecta el stick (USB 3.0 directo).')
            break
    if code == ncs_server.EX_TEMPFAIL:
        print('La NCS1 sigue sin inicializar: reconéctala directo a un puerto USB 3.0 '
              '(no al hub), revisa `lsusb | grep 03e7` y vuelve a intentar.')
    sys.exit(code)


if __name__ == '__main__':
    main()
