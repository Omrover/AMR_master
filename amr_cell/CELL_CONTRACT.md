# Contrato con la celda (FactoryTalk Optix) por MQTT

Optix, el HMI de la celda con el PLC y el UR3, **manda** al AMR: arranca y detiene la
rutina, lo manda a una zona y le avisa cuándo hay pieza y cuándo está libre la mesa
del UR3. El AMR le **reporta** su estado cada 0.5 s y cada pieza que entrega.
Adaptado del `optix_bridge.py` de referencia de la celda (`celda_man/`) y de la "Guía de
conexión MQTT para los responsables de AMR1 y AMR2" (01/12/2026).

## Broker y credenciales

- **Broker:** uno solo, el de Optix, para todos los AMR (puerto 1884, sin TLS). No es el
  interno del robot.
- **Usuario y tópicos:** cada AMR tiene los suyos. `amr1/...` con el usuario `amr1`,
  `amr2/...` con `amr2`. `amr/...` es del primer AMR y no se usa.
- **Credenciales:** en `~/.config/tlaloc/optix.env` (carpeta 700, archivo 600), como dice la
  guía. Sin ese archivo el nodo no arranca. Si `AMR_ID` no coincide con el usuario, tampoco:

```
OPTIX_MQTT_HOST=<IP vigente del broker>
OPTIX_MQTT_PORT=1884
OPTIX_MQTT_USER=amr1
OPTIX_MQTT_PASS=...
AMR_ID=amr1
```

- **Del `AMR_ID` salen:**
  - el prefijo de los tópicos (`amr1`);
  - el Client ID único (`TLALOC_AMR1_NUC`).
  Si otro proceso usa el mismo Client ID, el broker desconecta a uno de los dos.
- **Para probar sin Optix:** `sim:=true`, que usa el broker local del robot (127.0.0.1:18883)
  sin usuario y con el prefijo `amr`.

## Formato (fijo, el de Optix)

```json
{"Timestamp": "2026-12-01T09:30:00-06:00",
 "Records": [{"TagName": "Comando", "Value": "IR_A"}, {"TagName": "Zona", "Value": "UR3"}]}
```

`TagName` puede venir con ruta (`Model/AMR/Comando`): se usa el último tramo. Un payload
que no es JSON se toma como el comando en texto plano.

## Tópicos

Con `<amr>` = el `AMR_ID` (`amr1` o `amr2`):

| Tópico | Dirección | QoS / retain | Tags |
|---|---|---|---|
| `<amr>/comando` | Optix → AMR | 1, sin retener | `Comando`, `Zona` (solo en `IR_A`) |
| `<amr>/estado` | AMR → Optix | 1, retenido, cada 0.5 s; LWT `{Conectado: false}` retenido | Conectado, Modo, EnMovimiento, Paro, LocalizacionOK, BateriaPct, BateriaNivel, X, Y, Yaw, ZonaActual |
| `<amr>/rutina` | AMR → Optix | 1, retenido, cada 0.5 s y en cada cambio | Rutina, Paso, Ciclos, Respuesta |
| `<amr>/pieza_entregada` | AMR → Optix | 1 | `PiezaEntregada` = número de ciclo |

**Valores reales o marcados:** `Paro` sin dato del MCU se publica `true` (nunca `false` sin
evidencia). `LocalizacionOK` sale de la TF real. Con navegación o brazo simulados,
`Respuesta` empieza con `[SIM]`.

**Significado de los tags:**

| Tag | Valor |
|---|---|
| `Conectado` | true; el LWT lo pone en false si el nodo se cae |
| `Modo` | `ARMADO` (puede moverse), `BLOQUEADO` (paro), `FALLA` (falla o sin enlace con el MCU), `DESCONOCIDO` (sin `/llc/status`) |
| `EnMovimiento` | true mientras navega o el brazo trabaja |
| `Paro` | e-stop activo; true si no hay dato |
| `LocalizacionOK` | TF `map → base_footprint` con menos de 2 s |
| `BateriaPct`, `BateriaNivel` | % (−1 sin dato); `OK`, `BAJA` (≤ 21.0 V), `CRITICA` (≤ 19.8 V), `SIN_DATO` |
| `X`, `Y`, `Yaw` | Pose en `map` (m, m, °); si no hay mapa, en `odom` |
| `ZonaActual` | `INICIO`, `UR3`, `CARGA`, `EN_CAMINO`, `RETORNO` |
| `Rutina` | `DETENIDA`, `EJECUTANDO`, `TERMINANDO` (batería baja, termina la entrega), `A_CARGA` |
| `Paso` | `RECOGIENDO_PIEZA`, `YENDO_A_UR3`, `ESPERANDO_MESA`, `DEJANDO_PIEZA`, `REGRESANDO_A_INICIO`, `ESPERANDO_PIEZA`, `YENDO_A_CARGA`, `EN_CARGA`, `EN_<ZONA>`, `NINGUNO` |
| `Ciclos` | Piezas entregadas desde que arrancó el nodo |
| `Respuesta` | Texto de la última respuesta o evento (`INICIAR: OK`, `Rutina DETENIDA: ...`) |

## Comandos

| Comando | Efecto |
|---|---|
| `INICIAR` | Arranca la rutina. Se rechaza con batería BAJA/CRÍTICA o si el robot está bloqueado (paro, falla) |
| `DETENER` | Cancela la navegación y la acción del brazo; rutina `DETENIDA` |
| `ARMAR` | Responde si el robot puede moverse (en este robot no hay un "gate" que armar) |
| `IR_A` + `Zona` | Va a `INICIO`, `UR3` o `CARGA` fuera de la rutina. Se rechaza con la rutina en curso |
| `PIEZA_LISTA` | Hay pieza nueva en INICIO |
| `MESA_LIBRE` | El UR3 ya vació su mesa |
| `ESTADO` | Solo responde (fuerza una publicación de estado) |

## Rutina (una pieza por ciclo)

```
INICIO: recoger pieza → ir a UR3 → (esperar MESA_LIBRE si la mesa está ocupada) → dejar pieza
  → publicar PiezaEntregada → regresar a INICIO → (esperar PIEZA_LISTA) → ...
```

- **Al arrancar** se supone que ya hay pieza en INICIO y que la mesa del UR3 está vacía.
- **Batería BAJA:** termina la entrega en curso y se va a CARGA.
- **Batería CRÍTICA:** deja de navegar a donde iba y se va a CARGA (no interrumpe el brazo).
- **Paro, falla del MCU, sin `/llc/status` o localización perdida:** la rutina se DETIENE;
  hay que mandar `INICIAR` otra vez. Si llevaba la pieza a bordo, sigue a UR3.

**Pasos con el robot real** (`navegacion_real: true`, `brazo_simulado: false`):
- **Recoger:** `move_arm scan` → `detect_object` (`piece_class`) → `pick_object FROM_POSE` →
  `place_object TO_TRAY` → `stow`.
- **Dejar:** `pick_object FROM_TRAY` → `place_object TO_POSE` en `drop_pose` (relativa al robot
  al llegar a UR3) → `stow`.
- **Navegar:** Nav2 a la zona de `zonas.yaml`. A CARGA, con `carga_dock_id`, acopla con
  opennav_docking y desacopla al salir.

## Seguridad
- **Velocidades:** el nodo nunca publica velocidades. Detener = cancelar las metas de Nav2 y del brazo.
- **Paro físico:** se libera solo al soltar el botón, pero la rutina no se reanuda: Optix
  tiene que mandar `INICIAR`. Además, el MCU no mueve la base hasta recibir un `cmd/vel` en
  cero tras liberar.
