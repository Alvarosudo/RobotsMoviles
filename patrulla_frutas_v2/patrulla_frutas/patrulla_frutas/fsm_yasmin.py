"""Coordinador con MÁQUINA DE ESTADOS (YASMIN 6.x).

Tarea:
  1. BARRIDO. Recorrer los waypoints (cestas). En cada uno el robot se para, cuenta las
     frutas y las apunta en el inventario. Si ve una fruta que NO es de las esperadas,
     hace una foto, va a la zona de esa fruta, vuelve a la cesta y sigue observando.
  2. REPOSICIÓN (simulada, solo tras el primer barrido). Para cada fruta de la que falte
     alguna unidad respecto a los mínimos de la misión: ir a su almacén (su zona) a
     "recogerlas" y llevarlas a cada cesta en la que falten.
  El inventario (~/patrulla_frutas/inventario.txt) se reescribe en cada cambio.

Estados y transiciones:

  SIGUIENTE_WAYPOINT --navegar--> IR_A_WAYPOINT      --fin_barrido--> PLANIFICAR_REPOSICION
  IR_A_WAYPOINT  --ok--> OBSERVAR              --fallo--> COMPROBAR_INTENTOS
  COMPROBAR_INTENTOS --reintentar--> IR_A_WAYPOINT  --saltar--> SIGUIENTE_WAYPOINT
  OBSERVAR --despejado--> AVANZAR --> SIGUIENTE_WAYPOINT
  OBSERVAR --intrusa--> HACER_FOTO --> IR_A_ZONA --> ANOTAR_* --> VOLVER --> OBSERVAR

  PLANIFICAR_REPOSICION --reponer--> SIGUIENTE_PASO    --nada--> FIN_VUELTA
  SIGUIENTE_PASO --navegar--> IR_A_PASO --ok--> PASO_HECHO   --> SIGUIENTE_PASO
                                        --fallo--> PASO_FALLIDO --> SIGUIENTE_PASO
  SIGUIENTE_PASO --fin--> FIN_VUELTA --otra--> SIGUIENTE_WAYPOINT  --fin--> completada

Ningún estado procesa imágenes ni mueve el robot "a mano": eso lo hacen el detector
y Nav2. Los estados solo escuchan, llaman a servicios y lanzan acciones.

El inventario y el plan de reposición NO van en el blackboard: son objetos Python
(logica.Inventario y logica.PlanReposicion) que se pasan a los estados al construirlos.
En el blackboard solo hay datos sencillos (índices, el destino actual...).

ros2 run patrulla_frutas fsm_yasmin --ros-args -p mision:=/ruta/a/mision.yaml
"""
import time
from threading import Event

import rclpy
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from yasmin import Blackboard, CbState, State, StateMachine
from yasmin_ros import ActionState, ServiceState
from yasmin_ros.basic_outcomes import ABORT, CANCEL, SUCCEED
from yasmin_ros.yasmin_node import YasminNode
from yasmin_viewer import YasminViewerPub

from .comun import (ACCION_NAV, CARPETA_INFORMES, FICHERO_INVENTARIO, SRV_FOTO,
                    TOPIC_FRUTAS, Inventario, PlanReposicion, buscar_intrusa,
                    cargar_mision, frutas_sin_zona, guardar_informe, max_conteo,
                    mision_por_defecto, parsear_conteo, pose_de)

# Outcomes propios
NAVEGAR, FIN, FIN_BARRIDO = 'navegar', 'fin', 'fin_barrido'
INTRUSA, DESPEJADO = 'intrusa', 'despejado'
REINTENTAR, SALTAR = 'reintentar', 'saltar'
REPONER, NADA, OTRA = 'reponer', 'nada', 'otra'
SIN_FOTO = 'sin_foto'
HECHO = 'hecho'


def log():
    return YasminNode.get_instance().get_logger()


# ---------------------------------------------------------------------------
# Estados
# ---------------------------------------------------------------------------
class NavegarA(ActionState):
    """Navega al punto guardado en blackboard[clave] ({'x','y','yaw', ...}).

    La misma clase sirve para IR_A_WAYPOINT, IR_A_ZONA, VOLVER e IR_A_PASO: lo único
    que cambia es de qué variable del blackboard sale el destino.
    """

    def __init__(self, clave: str):
        self.clave = clave
        super().__init__(NavigateToPose, ACCION_NAV, self.crear_goal,
                         feedback_handler=self.feedback)

    def crear_goal(self, blackboard):
        destino = blackboard[self.clave]
        log().info(f'Navegando a {destino.get("nombre", self.clave)} '
                   f'({destino["x"]:.1f}, {destino["y"]:.1f})')
        goal = NavigateToPose.Goal()
        goal.pose = pose_de(destino)
        return goal

    def feedback(self, blackboard, feedback):
        log().info(f'Faltan {feedback.distance_remaining:.2f} m', throttle_duration_sec=2.0)


class Observar(State):
    """Escucha al detector durante 'tiempo' segundos y CUENTA las frutas de la cesta.

    -> INTRUSA   si ve una fruta no esperada en este waypoint (y no gestionada ya).
                 Deja en el blackboard 'zona_destino' y apunta la incidencia.
    -> DESPEJADO si pasa el tiempo sin ver nada fuera de sitio.
    En los dos casos apunta en el inventario lo que ha contado (el máximo de cada fruta
    durante la observación).

    Como EsperarRojo en buscar_rojo: la suscripción se crea al entrar y se destruye al
    salir, así que las frutas vistas mientras el robot va o vuelve de una zona no cuentan.
    """

    def __init__(self, inv: Inventario, tiempo: float, asentamiento: float):
        super().__init__([INTRUSA, DESPEJADO, CANCEL])
        self.nodo = YasminNode.get_instance()
        self.inv = inv
        self.tiempo = tiempo
        self.asentamiento = asentamiento   # s que se ignoran al llegar (la imagen aún "se mueve")
        self.encontrada = Event()

    def execute(self, blackboard):
        wp = blackboard['wp_actual']
        self.esperadas = set(wp['frutas_esperadas'])
        self.gestionadas = set(blackboard['gestionadas'].get(wp['nombre'], []))
        self.zonas = blackboard['zonas']
        self.intrusa = None
        self.sin_zona = []
        self.conteo = {}
        self.t_inicio = time.monotonic()
        self.encontrada.clear()
        log().info(f'Observando {wp["nombre"]} (esperadas: {sorted(self.esperadas)})')

        sub = self.nodo.create_subscription(String, TOPIC_FRUTAS, self.detector_cb, 10)
        try:
            self.encontrada.wait(timeout=self.tiempo)   # bloquea el estado, no el nodo
        finally:
            self.nodo.destroy_subscription(sub)

        # Inventario: se apunta en este hilo (no en el callback) para no escribir el
        # fichero desde dos hilos a la vez
        self.inv.registrar_observacion(wp['nombre'], dict(self.conteo))
        for fruta in self.sin_zona:
            self.inv.nueva_incidencia(wp, fruta, None)
        log().info(f'{wp["nombre"]}: {self.conteo or "sin frutas"}')

        # El blackboard se modifica leyendo, cambiando y volviendo a escribir: no
        # contéis con que mutar "en el sitio" un objeto del blackboard se conserve.
        gestionadas = blackboard['gestionadas']
        gestionadas[wp['nombre']] = sorted(self.gestionadas)
        blackboard['gestionadas'] = gestionadas

        if self.is_canceled():
            return CANCEL
        if self.intrusa is None:
            log().info(f'{wp["nombre"]}: nada fuera de sitio')
            return DESPEJADO

        fruta = self.intrusa
        blackboard['zona_destino'] = dict(self.zonas[fruta], nombre=f'zona de {fruta}')
        self.inv.nueva_incidencia(wp, fruta, self.zonas[fruta])
        log().warn(f'¡{fruta} fuera de sitio en {wp["nombre"]}!')
        return INTRUSA

    def detector_cb(self, msg):
        if self.encontrada.is_set() or time.monotonic() - self.t_inicio < self.asentamiento:
            return
        conteo = parsear_conteo(msg.data)
        self.conteo = max_conteo(self.conteo, conteo)
        fruta = buscar_intrusa(set(conteo), self.esperadas, self.gestionadas)
        if fruta is None:
            return
        self.gestionadas.add(fruta)           # no volver a reaccionar a esta fruta aquí
        if fruta not in self.zonas:
            log().warn(f'{fruta} fuera de sitio pero no tiene zona en la misión')
            self.sin_zona.append(fruta)
            return
        self.intrusa = fruta
        self.encontrada.set()

    def cancel_state(self):
        self.encontrada.set()                 # para poder salir con Ctrl-C
        super().cancel_state()


class HacerFoto(ServiceState):
    def __init__(self, inv: Inventario):
        self.inv = inv
        super().__init__(Trigger, SRV_FOTO, self.crear_peticion,
                         outcomes=[SIN_FOTO], response_handler=self.respuesta)

    def crear_peticion(self, blackboard):
        return Trigger.Request()

    def respuesta(self, blackboard, respuesta):
        if not respuesta.success:
            log().warn(f'Sin foto: {respuesta.message}')
            return SIN_FOTO
        self.inv.actualizar_incidencia('foto', respuesta.message)
        return SUCCEED


# ---------------------------------------------------------------------------
# Montar la máquina
# ---------------------------------------------------------------------------
def crear_maquina(inv: Inventario, plan: PlanReposicion, tiempo_observacion, asentamiento):
    """Los estados de cálculo son funciones locales (closures): así pueden usar
    'inv' y 'plan' sin tener que meterlos en el blackboard."""

    # ---- Barrido ----
    def siguiente_waypoint(bb):
        if bb['indice'] >= len(bb['ruta']):
            return FIN_BARRIDO
        wp = bb['ruta'][bb['indice']]
        bb['wp_actual'] = wp
        bb['intentos'] = 0
        inv.empezar_visita(wp['nombre'])
        return NAVEGAR

    def avanzar(bb):
        bb['indice'] += 1
        return HECHO

    def comprobar_intentos(bb):
        bb['intentos'] += 1
        nombre = bb['wp_actual']['nombre']
        if bb['intentos'] < bb['max_intentos']:
            log().warn(f'No se llegó a {nombre}, reintentando')
            return REINTENTAR
        log().error(f'{nombre} inalcanzable: se salta')
        inv.marcar_inalcanzable(nombre)
        bb['indice'] += 1
        return SALTAR

    def anotar(estado):
        def cb(bb):
            inv.actualizar_incidencia('estado', estado)
            return HECHO
        return cb

    # ---- Reposición ----
    def planificar(bb):
        n = plan.preparar()               # 0 si ya se hizo (vueltas > 1) o reponer: false
        if n:
            log().info(f'Reposición: {n} pasos')
            return REPONER
        return NADA

    def siguiente_paso(bb):
        paso = plan.siguiente()
        if paso is None:
            return FIN
        bb['paso_destino'] = dict(paso['punto'])
        return NAVEGAR

    def paso_terminado(ok):
        def cb(bb):
            plan.terminar(ok)
            return HECHO
        return cb

    def fin_vuelta(bb):
        bb['vuelta'] += 1
        if 0 < bb['vueltas'] <= bb['vuelta']:       # vueltas = 0 -> patrulla infinita
            inv.set_fase('misión terminada')
            return FIN
        bb['indice'] = 0
        inv.nueva_vuelta()
        return OTRA

    sm = StateMachine(outcomes=['completada', 'cancelada'], handle_sigint=True)

    sm.add_state('SIGUIENTE_WAYPOINT', CbState([NAVEGAR, FIN_BARRIDO], siguiente_waypoint),
                 transitions={NAVEGAR: 'IR_A_WAYPOINT', FIN_BARRIDO: 'PLANIFICAR_REPOSICION'})
    sm.add_state('IR_A_WAYPOINT', NavegarA('wp_actual'),
                 transitions={SUCCEED: 'OBSERVAR', ABORT: 'COMPROBAR_INTENTOS',
                              CANCEL: 'cancelada'})
    sm.add_state('COMPROBAR_INTENTOS', CbState([REINTENTAR, SALTAR], comprobar_intentos),
                 transitions={REINTENTAR: 'IR_A_WAYPOINT', SALTAR: 'SIGUIENTE_WAYPOINT'})
    sm.add_state('OBSERVAR', Observar(inv, tiempo_observacion, asentamiento),
                 transitions={INTRUSA: 'HACER_FOTO', DESPEJADO: 'AVANZAR',
                              CANCEL: 'cancelada'})
    sm.add_state('AVANZAR', CbState([HECHO], avanzar),
                 transitions={HECHO: 'SIGUIENTE_WAYPOINT'})

    # --- Gestión de la fruta intrusa ---
    # Si la foto falla seguimos igual: la foto es "deseable", llevarla a su zona es la tarea
    sm.add_state('HACER_FOTO', HacerFoto(inv),
                 transitions={SUCCEED: 'IR_A_ZONA', SIN_FOTO: 'IR_A_ZONA', ABORT: 'IR_A_ZONA'})
    sm.add_state('IR_A_ZONA', NavegarA('zona_destino'),
                 transitions={SUCCEED: 'ANOTAR_EN_ZONA', ABORT: 'ANOTAR_ZONA_FALLIDA',
                              CANCEL: 'cancelada'})
    sm.add_state('ANOTAR_EN_ZONA', CbState([HECHO], anotar('llevada_a_zona')),
                 transitions={HECHO: 'VOLVER'})
    sm.add_state('ANOTAR_ZONA_FALLIDA', CbState([HECHO], anotar('zona_inalcanzable')),
                 transitions={HECHO: 'VOLVER'})
    # Volvemos al waypoint donde estábamos y observamos otra vez (puede haber más intrusas)
    sm.add_state('VOLVER', NavegarA('wp_actual'),
                 transitions={SUCCEED: 'OBSERVAR', ABORT: 'AVANZAR', CANCEL: 'cancelada'})

    # --- Reposición simulada (tras el primer barrido) ---
    sm.add_state('PLANIFICAR_REPOSICION', CbState([REPONER, NADA], planificar),
                 transitions={REPONER: 'SIGUIENTE_PASO', NADA: 'FIN_VUELTA'})
    sm.add_state('SIGUIENTE_PASO', CbState([NAVEGAR, FIN], siguiente_paso),
                 transitions={NAVEGAR: 'IR_A_PASO', FIN: 'FIN_VUELTA'})
    sm.add_state('IR_A_PASO', NavegarA('paso_destino'),
                 transitions={SUCCEED: 'PASO_HECHO', ABORT: 'PASO_FALLIDO',
                              CANCEL: 'cancelada'})
    sm.add_state('PASO_HECHO', CbState([HECHO], paso_terminado(True)),
                 transitions={HECHO: 'SIGUIENTE_PASO'})
    sm.add_state('PASO_FALLIDO', CbState([HECHO], paso_terminado(False)),
                 transitions={HECHO: 'SIGUIENTE_PASO'})
    sm.add_state('FIN_VUELTA', CbState([OTRA, FIN], fin_vuelta),
                 transitions={OTRA: 'SIGUIENTE_WAYPOINT', FIN: 'completada'})

    sm.validate()        # todos los outcomes llevan a algún sitio: si no, falla YA
    return sm


def main():
    rclpy.init()
    nodo = YasminNode.get_instance()
    nodo.declare_parameter('mision', '')
    nodo.declare_parameter('tiempo_observacion', 6.0)     # s parado en cada waypoint
    nodo.declare_parameter('asentamiento', 1.0)
    nodo.declare_parameter('max_intentos', 3)
    nodo.declare_parameter('carpeta_informes', CARPETA_INFORMES)
    nodo.declare_parameter('fichero_inventario', FICHERO_INVENTARIO)
    p = lambda n: nodo.get_parameter(n).value  # noqa: E731

    mision = cargar_mision(p('mision') or mision_por_defecto())
    for fruta in sorted(frutas_sin_zona(mision)):
        nodo.get_logger().warn(f'La fruta "{fruta}" no tiene zona/almacén definido')

    inv = Inventario(mision, p('fichero_inventario'))
    plan = PlanReposicion(mision, inv)
    nodo.get_logger().info(f'Inventario en tiempo real: {inv.fichero}')

    sm = crear_maquina(inv, plan, p('tiempo_observacion'), p('asentamiento'))

    blackboard = Blackboard()
    blackboard['ruta'] = mision['ruta']
    blackboard['zonas'] = mision['zonas']
    blackboard['vueltas'] = mision['vueltas']
    blackboard['vuelta'] = 0
    blackboard['indice'] = 0
    blackboard['intentos'] = 0
    blackboard['max_intentos'] = p('max_intentos')
    blackboard['gestionadas'] = {}       # waypoint -> lista de frutas ya gestionadas allí

    YasminViewerPub(sm, 'PATRULLA_FRUTAS')   # ros2 run yasmin_viewer yasmin_viewer_node

    inv.nueva_vuelta()
    try:
        resultado = sm(blackboard)
        if resultado != 'completada':
            inv.set_fase(f'misión {resultado}')
        nodo.get_logger().info(f'Misión terminada: {resultado}')
    except Exception as e:                 # Ctrl-C con handle_sigint=True acaba aquí
        inv.set_fase(f'misión interrumpida ({e})')
        nodo.get_logger().warn(f'Misión interrumpida: {e}')
    finally:
        # Pase lo que pase, guardamos lo que se haya encontrado hasta ahora
        copia = inv.guardar_copia()
        informe = guardar_informe(inv.incidencias, p('carpeta_informes'))
        nodo.get_logger().info(f'{len(inv.incidencias)} mal colocadas. Informe: {informe}. '
                               f'Inventario: {copia}')
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
