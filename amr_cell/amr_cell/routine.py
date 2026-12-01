"""Rutina de la celda (una pieza por ciclo) como máquina de estados pura, sin ROS.

    INICIO: recoger pieza -> ir a UR3 -> (esperar MESA_LIBRE si la mesa está ocupada)
    -> dejar pieza -> PiezaEntregada -> regresar a INICIO -> esperar PIEZA_LISTA -> ...

Misma lógica que el optix_bridge de referencia de la celda (celda_man/optix_bridge.py),
separada de ROS para probarla sola. Batería BAJA: termina la entrega en curso y va a
CARGA. CRÍTICA: deja de navegar a donde iba y va a CARGA (no interrumpe el brazo).
Paro, falla del MCU o pérdida de localización: la rutina se DETIENE (hay que dar
INICIAR otra vez).

No ejecuta nada: cada método devuelve acciones que el nodo ejecuta
    ('nav', ZONA)   navegar (a CARGA: acoplar al dock si hay)
    ('arm', TAREA)  RECOGER o DEJAR
    ('cancel',)     cancelar el paso en curso
    ('piece', n)    publicar PiezaEntregada = n
y el nodo le avisa con step_done(ok, detalle) cuando termina el paso.
"""

DETENIDA = 'DETENIDA'
EJECUTANDO = 'EJECUTANDO'
TERMINANDO = 'TERMINANDO'
A_CARGA = 'A_CARGA'
ZONES = ('INICIO', 'UR3', 'CARGA')
WAITING = ('ESPERANDO_MESA', 'ESPERANDO_PIEZA')


class Routine(object):

    def __init__(self):
        self.rutina = DETENIDA
        self.paso = 'NINGUNO'
        self.zona_actual = 'INICIO'      # se supone que arranca en INICIO
        self.destino = None
        self.step = None                 # 'nav' | 'arm' | None: paso en curso
        self.con_pieza = False
        self.pieza_disponible = True     # la primera pieza ya está en la mesa de INICIO
        self.mesa_libre = True           # al inicio la mesa del UR3 está vacía
        self.ciclos = 0
        self.respuesta = 'NUC lista'
        self.changed = True              # hay algo nuevo que publicar

    # ------------------------------------------------------------------ utilidades

    def say(self, text):
        self.respuesta = text
        self.changed = True

    def zona_tag(self):
        if self.destino is not None:
            if self.destino == 'INICIO' and self.zona_actual == 'UR3':
                return 'RETORNO'
            return 'EN_CAMINO'
        return self.zona_actual

    def busy(self):
        return self.step is not None

    def _nav(self, zone, paso):
        self.destino = zone
        self.paso = paso
        self.step = 'nav'
        self.changed = True
        return [('nav', zone)]

    def _arm(self, task, paso):
        self.paso = paso
        self.step = 'arm'
        self.changed = True
        return [('arm', task)]

    def stop(self, text):
        """Detiene la rutina y cancela el paso en curso."""
        acts = []
        if self.step is not None:
            acts.append(('cancel',))
            if self.step == 'nav':
                self.zona_actual = 'EN_CAMINO'   # quedó entre zonas
        self.step = None
        self.rutina = DETENIDA
        self.paso = 'NINGUNO'
        self.destino = None
        self.say(text)
        return acts

    # ------------------------------------------------------------------ comandos de Optix

    def command(self, cmd, zone='', blocked=None, battery='OK', zone_ok=None):
        """blocked: None si el robot puede moverse, si no la razón (paro, falla...).
        zone_ok(zona): False si navegar a esa zona es imposible (sin coordenadas)."""
        if cmd == 'DETENER':
            return self.stop('DETENER: OK, AMR detenido')
        if cmd == 'ARMAR':
            self.say('ARMAR: OK' if blocked is None else f'ARMAR: rechazado, {blocked}')
            return []
        if cmd == 'INICIAR':
            if self.rutina in (EJECUTANDO, TERMINANDO, A_CARGA):
                self.say(f'INICIAR: ignorado, la rutina ya está en {self.rutina}')
                return []
            if battery in ('BAJA', 'CRITICA'):
                self.say(f'INICIAR: rechazado, batería {battery}. Mandar a CARGA')
                return []
            if blocked is not None:
                self.say(f'INICIAR: rechazado, {blocked}')
                return []
            self.rutina = EJECUTANDO
            self.say('INICIAR: OK')
            return self.next_step()
        if cmd == 'IR_A':
            if zone not in ZONES:
                self.say(f'IR_A: zona inválida "{zone}" (usar INICIO, UR3 o CARGA)')
                return []
            if self.rutina in (EJECUTANDO, TERMINANDO):
                self.say('IR_A: rechazado, hay una rutina en curso (mandar DETENER primero)')
                return []
            if zone_ok is not None and not zone_ok(zone):
                self.say(f'IR_A {zone}: rechazado, la zona no tiene coordenadas en zonas.yaml')
                return []
            if blocked is not None:
                self.say(f'IR_A {zone}: rechazado, {blocked}')
                return []
            acts = []
            if self.step is not None:            # otro IR_A en curso: se reemplaza
                acts.append(('cancel',))
                self.step = None
                if self.destino is not None:
                    self.zona_actual = 'EN_CAMINO'
            self.rutina = A_CARGA if zone == 'CARGA' else DETENIDA
            acts += self._nav(zone, 'YENDO_A_CARGA' if zone == 'CARGA' else f'YENDO_A_{zone}')
            self.say(f'IR_A {zone}: OK')
            return acts
        if cmd == 'PIEZA_LISTA':
            self.pieza_disponible = True
            self.say('PIEZA_LISTA: registrada')
            return self.next_step() if self.paso == 'ESPERANDO_PIEZA' else []
        if cmd == 'MESA_LIBRE':
            self.mesa_libre = True
            self.say('MESA_LIBRE: registrada')
            return self.next_step() if self.paso == 'ESPERANDO_MESA' else []
        if cmd == 'ESTADO':
            self.say('ESTADO: OK')
            return []
        self.say(f'Comando desconocido: {cmd}')
        return []

    # ------------------------------------------------------------------ pasos

    def next_step(self):
        """Decide el siguiente paso según la situación (si no hay uno en curso)."""
        if self.step is not None:
            return []
        if self.rutina == A_CARGA:
            if self.zona_actual == 'CARGA':
                self.rutina = DETENIDA
                self.paso = 'EN_CARGA'
                self.say('Llegó a CARGA')
                return []
            return self._nav('CARGA', 'YENDO_A_CARGA')
        if self.rutina not in (EJECUTANDO, TERMINANDO):
            return []
        if self.con_pieza:
            if self.zona_actual != 'UR3':
                return self._nav('UR3', 'YENDO_A_UR3')
            if self.mesa_libre:
                return self._arm('DEJAR', 'DEJANDO_PIEZA')
            if self.paso != 'ESPERANDO_MESA':
                self.paso = 'ESPERANDO_MESA'
                self.changed = True
            return []
        if self.rutina == TERMINANDO:
            self.rutina = A_CARGA
            self.say('Batería BAJA: entrega terminada, va a CARGA')
            return self.next_step()
        if self.zona_actual != 'INICIO':
            return self._nav('INICIO', 'REGRESANDO_A_INICIO')
        if self.pieza_disponible:
            return self._arm('RECOGER', 'RECOGIENDO_PIEZA')
        if self.paso != 'ESPERANDO_PIEZA':
            self.paso = 'ESPERANDO_PIEZA'
            self.changed = True
        return []

    def step_done(self, ok, detail=''):
        """El nodo terminó el paso en curso (ok=False: falló, detail dice por qué)."""
        kind, self.step = self.step, None
        if kind is None:
            return []                            # se había cancelado
        if not ok:
            if kind == 'nav':
                self.zona_actual = 'EN_CAMINO'
                self.destino = None
            return self.stop(f'Rutina DETENIDA: {detail}')
        if kind == 'nav':
            self.zona_actual, self.destino = self.destino, None
            if self.rutina == DETENIDA:          # fue un IR_A manual
                self.paso = f'EN_{self.zona_actual}'
                self.say(f'Llegó a {self.zona_actual}')
                return []
        elif self.paso == 'RECOGIENDO_PIEZA':
            self.con_pieza = True
            self.pieza_disponible = False
        elif self.paso == 'DEJANDO_PIEZA':
            self.con_pieza = False
            self.mesa_libre = False
            self.ciclos += 1
            self.say(f'Pieza entregada (ciclo {self.ciclos})')
            return [('piece', self.ciclos)] + self.next_step()
        self.changed = True
        return self.next_step()

    # ------------------------------------------------------------------ seguridad y batería

    def tick(self, estop, fault, loc_ok, battery):
        """Cada ciclo. estop/loc_ok None = sin dato (se toma como paro / sin localización)."""
        if self.rutina != DETENIDA or self.step is not None:
            if estop is not False:
                return self.stop('Rutina DETENIDA: paro de emergencia (o sin estado del paro)')
            if fault:
                return self.stop('Rutina DETENIDA: falla del MCU')
            if loc_ok is not True:
                return self.stop('Rutina DETENIDA: localización inválida')
            if battery == 'CRITICA' and self.rutina in (EJECUTANDO, TERMINANDO):
                self.rutina = A_CARGA
                self.say('Batería CRÍTICA: va a CARGA')
                acts = []
                if self.step == 'nav':           # deja de ir a donde iba; el brazo termina
                    acts.append(('cancel',))
                    self.step = None
                    self.destino = None
                    self.zona_actual = 'EN_CAMINO'
                return acts + self.next_step()
            if battery == 'BAJA' and self.rutina == EJECUTANDO:
                self.rutina = TERMINANDO
                self.say('Batería BAJA: termina la entrega y va a CARGA')
        if self.step is None and self.paso in WAITING:
            return self.next_step()
        return []
