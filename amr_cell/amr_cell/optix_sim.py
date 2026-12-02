"""Optix simulado: manda comandos al AMR y muestra lo que reporta (sin ROS).

    ros2 run amr_cell optix_sim                          # broker local 127.0.0.1:18883
    ros2 run amr_cell optix_sim --send INICIAR           # un comando y sale
    ros2 run amr_cell optix_sim --auto --cycles 10       # hace de celda: 10 ciclos solos
    ros2 run amr_cell optix_sim --prefix amr1 --host <broker> --port 1884 --user amr1 \
        --password ... --watch                           # solo mirar (broker real)

Con el broker real de la celda usa --watch: los comandos los manda Optix, y su guía
pide no publicar comandos desde los AMR durante las pruebas.

Interactivo: escribe un comando (INICIAR, DETENER, ARMAR, IR_A UR3, PIEZA_LISTA,
MESA_LIBRE, ESTADO) y Enter; q para salir. Muestra los cambios de amr/estado
(Rutina, Paso, ZonaActual, Ciclos, Respuesta, Modo, Paro) y cada pieza entregada.

--auto hace lo que haría la celda: cuando el AMR espera pieza manda PIEZA_LISTA y
cuando espera mesa manda MESA_LIBRE (tras --delay s), hasta --cycles entregas. Es la
prueba de varios ciclos seguidos (criterio M8) sin operador.
"""
import argparse
import os
import sys
import threading
import time

from amr_cell import optix
from amr_cell.mqtt_support import make_client

SHOW = ('Modo', 'Paro', 'Rutina', 'Paso', 'ZonaActual', 'Ciclos', 'Respuesta')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=18883)
    ap.add_argument('--user', default='')
    ap.add_argument('--password', default='')
    ap.add_argument('--prefix', default='amr', help='amr1, amr2... (el AMR_ID)')
    ap.add_argument('--client-id', default='', help='por defecto OPTIX_SIM_<pid> (único)')
    ap.add_argument('--watch', action='store_true', help='solo mirar, no manda nada')
    ap.add_argument('--send', default='', help='manda este comando y sale ("IR_A UR3")')
    ap.add_argument('--auto', action='store_true', help='responder como la celda')
    ap.add_argument('--cycles', type=int, default=3, help='con --auto: entregas y termina')
    ap.add_argument('--delay', type=float, default=2.0, help='con --auto: s antes de responder')
    args = ap.parse_args()

    top = optix.topics(args.prefix)
    last = {}
    state = {'delivered': 0, 'pending': None, 'done': threading.Event()}
    client = make_client(args.client_id or f'OPTIX_SIM_{os.getpid()}', username=args.user,
                         password=args.password)

    def send(text):
        if args.watch:
            print('(--watch: no se manda nada)', flush=True)
            return
        parts = text.strip().split()
        if not parts:
            return
        tags = {'Comando': parts[0].upper()}
        if len(parts) > 1:
            tags['Zona'] = parts[1].upper()
        client.publish(top['comando'], optix.payload(tags), qos=1)
        print(f'>> {" ".join(parts).upper()}', flush=True)

    def on_connect(c, userdata, flags, rc):
        c.subscribe([(top['estado'], 1), (top['rutina'], 1), (top['pieza'], 1)])
        print(f'conectado a {args.host}:{args.port} ({args.prefix}/...)', flush=True)

    def on_message(c, userdata, m):
        tags = optix.read(m.payload)
        if m.topic == top['pieza']:
            state['delivered'] = int(tags.get('PiezaEntregada', 0) or 0)
            print(f'** PiezaEntregada = {state["delivered"]}', flush=True)
            if args.auto and state['delivered'] >= args.cycles:
                state['done'].set()
            return
        if tags.get('Conectado') is False and len(tags) == 1:
            print('-- el AMR se desconectó (LWT)', flush=True)
            return
        # estado y rutina llegan en mensajes separados: solo los tags de este mensaje
        diff = {k: tags[k] for k in SHOW if k in tags and tags[k] != last.get(k)}
        last.update(tags)
        if diff:
            print('   ' + '  '.join(f'{k}={v}' for k, v in diff.items()), flush=True)
        if args.auto and 'Paso' in diff and not state['done'].is_set():
            reply = {'ESPERANDO_PIEZA': 'PIEZA_LISTA',
                     'ESPERANDO_MESA': 'MESA_LIBRE'}.get(tags.get('Paso'))
            if reply:
                state['pending'] = (time.monotonic() + args.delay, reply)

    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(args.host, args.port, 30)
    client.loop_start()
    time.sleep(0.5)
    try:
        if args.watch:
            while True:
                time.sleep(1)
        if args.send:
            send(args.send)
            time.sleep(1.5)
            return
        if args.auto:
            send('INICIAR')
            while not state['done'].wait(0.1):
                pend = state['pending']
                if pend and time.monotonic() >= pend[0]:
                    state['pending'] = None
                    send(pend[1])
            print(f'{args.cycles} entregas: listo', flush=True)
            return
        for line in sys.stdin:
            if line.strip().lower() in ('q', 'quit', 'salir'):
                break
            send(line)
    except KeyboardInterrupt:
        pass
    finally:
        client.loop_stop()
        client.disconnect()


if __name__ == '__main__':
    main()
