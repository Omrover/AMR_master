"""Rutina de la celda: ciclos completos, esperas, batería y paros (sin ROS)."""
from amr_cell.routine import Routine

OK = dict(estop=False, fault=False, loc_ok=True, battery='OK')


def done(r, ok=True, detail=''):
    return r.step_done(ok, detail)


def test_full_cycle_and_waits():
    r = Routine()
    assert r.command('INICIAR') == [('arm', 'RECOGER')]       # arranca en INICIO con pieza
    assert r.rutina == 'EJECUTANDO' and r.paso == 'RECOGIENDO_PIEZA'
    assert done(r) == [('nav', 'UR3')] and r.zona_tag() == 'EN_CAMINO'
    assert done(r) == [('arm', 'DEJAR')] and r.zona_actual == 'UR3'
    acts = done(r)
    assert acts == [('piece', 1), ('nav', 'INICIO')] and r.ciclos == 1
    assert r.zona_tag() == 'RETORNO'
    assert done(r) == [] and r.paso == 'ESPERANDO_PIEZA'       # la pieza 2 no está lista
    assert r.tick(**OK) == []
    assert r.command('PIEZA_LISTA') == [('arm', 'RECOGER')]
    assert done(r) == [('nav', 'UR3')]
    assert done(r) == [] and r.paso == 'ESPERANDO_MESA'        # el UR3 no ha vaciado la mesa
    assert r.command('MESA_LIBRE') == [('arm', 'DEJAR')]
    assert done(r)[0] == ('piece', 2)


def test_estop_stops_and_restart_resumes_with_piece():
    r = Routine()
    r.command('INICIAR')
    done(r)                                                   # ya tiene la pieza
    assert r.step == 'nav'
    acts = r.tick(estop=True, fault=False, loc_ok=True, battery='OK')
    assert acts == [('cancel',)] and r.rutina == 'DETENIDA' and r.zona_actual == 'EN_CAMINO'
    assert 'paro' in r.respuesta
    assert done(r) == []                                      # resultado tardío: se ignora
    assert r.command('INICIAR', blocked='paro de emergencia activo') == []
    assert 'rechazado' in r.respuesta
    assert r.command('INICIAR') == [('nav', 'UR3')]           # sigue con la pieza a bordo


def test_stale_status_counts_as_estop_and_localization_loss_stops():
    r = Routine()
    r.command('INICIAR')
    assert r.tick(estop=None, fault=False, loc_ok=True, battery='OK') == [('cancel',)]
    r = Routine()
    r.command('INICIAR')
    assert r.tick(estop=False, fault=False, loc_ok=False, battery='OK') == [('cancel',)]
    assert 'localización' in r.respuesta
    r = Routine()
    assert r.tick(estop=True, fault=True, loc_ok=False, battery='CRITICA') == []  # quieta


def test_battery_low_finishes_delivery_then_charges():
    r = Routine()
    r.command('INICIAR')
    done(r)                                                   # con pieza, yendo a UR3
    assert r.tick(estop=False, fault=False, loc_ok=True, battery='BAJA') == []
    assert r.rutina == 'TERMINANDO'
    assert done(r) == [('arm', 'DEJAR')]                      # la entrega sigue
    assert done(r) == [('piece', 1), ('nav', 'CARGA')] and r.rutina == 'A_CARGA'
    assert done(r) == [] and r.rutina == 'DETENIDA' and r.paso == 'EN_CARGA'
    assert r.command('INICIAR', battery='BAJA') == [] and 'CARGA' in r.respuesta


def test_battery_critical_aborts_navigation_but_not_the_arm():
    r = Routine()
    r.command('INICIAR')                                      # brazo recogiendo
    assert r.tick(estop=False, fault=False, loc_ok=True, battery='CRITICA') == []
    assert r.rutina == 'A_CARGA' and r.step == 'arm'          # espera al brazo
    assert done(r) == [('nav', 'CARGA')]
    r = Routine()
    r.command('INICIAR')
    done(r)                                                   # navegando a UR3
    acts = r.tick(estop=False, fault=False, loc_ok=True, battery='CRITICA')
    assert acts == [('cancel',), ('nav', 'CARGA')]


def test_manual_moves_and_rejections():
    r = Routine()
    assert r.command('IR_A', 'COCINA') == [] and 'inválida' in r.respuesta
    assert r.command('IR_A', 'UR3', zone_ok=lambda z: z != 'UR3') == []
    assert r.command('IR_A', 'UR3') == [('nav', 'UR3')] and r.rutina == 'DETENIDA'
    assert r.command('IR_A', 'INICIO') == [('cancel',), ('nav', 'INICIO')]   # reemplaza
    assert done(r) == [] and r.paso == 'EN_INICIO' and 'Llegó' in r.respuesta
    assert r.command('IR_A', 'CARGA') == [('nav', 'CARGA')] and r.rutina == 'A_CARGA'
    assert done(r) == [] and r.paso == 'EN_CARGA' and r.rutina == 'DETENIDA'
    r.command('INICIAR')
    assert r.command('IR_A', 'UR3') == [] and 'rutina en curso' in r.respuesta
    assert r.command('INICIAR') == [] and 'ignorado' in r.respuesta
    assert r.command('ARMAR', blocked='falla del MCU') == [] and 'rechazado' in r.respuesta
    assert r.command('FOO') == [] and 'desconocido' in r.respuesta
    assert r.command('DETENER') == [('cancel',)] and r.rutina == 'DETENIDA'


def test_failed_step_stops_with_reason():
    r = Routine()
    r.command('INICIAR')
    assert done(r, False, 'no vi la pieza') == []
    assert r.rutina == 'DETENIDA' and 'no vi la pieza' in r.respuesta and not r.con_pieza
