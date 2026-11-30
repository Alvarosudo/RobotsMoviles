"""Coordinador con MÁQUINA DE ESTADOS (YASMIN 6.x).

Tarea: recorrer los waypoints de la ruta. En cada uno, el robot se para y observa.
Si ve una fruta que NO es de las esperadas en ese waypoint, hace una foto, va a la
zona de esa fruta, vuelve al waypoint y sigue observando. Cuando no ve nada fuera de
sitio, pasa al siguiente waypoint.

Estados y transiciones (el dibujo lo genera yasmin_viewer, ver README):

  SIGUIENTE_WAYPOINT --navegar--> IR_A_WAYPOINT      --fin--> completada
  IR_A_WAYPOINT  --ok--> OBSERVAR              --fallo--> COMPROBAR_INTENTOS
  COMPROBAR_INTENTOS --reintentar--> IR_A_WAYPOINT  --saltar--> SIGUIENTE_WAYPOINT
  OBSERVAR --despejado--> AVANZAR --> SIGUIENTE_WAYPOINT
  OBSERVAR --intrusa--> HACER_FOTO --> IR_A_ZONA --> ANOTAR_* --> VOLVER --> OBSERVAR

Ningún estado procesa imágenes ni mueve el robot "a mano": eso lo hacen el detector
y Nav2. Los estados solo escuchan, llaman a servicios y lanzan acciones.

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

from .comun import (ACCION_NAV, CARPETA_INFORMES, SRV_FOTO, TOPIC_FRUTAS,
                    buscar_intrusa, cargar_mision, frutas_sin_zona,
                    guardar_informe, mision_por_defecto, nueva_incidencia,
                    parsear_frutas, pose_de)

# Outcomes propios
NAVEGAR, FIN = 'navegar', 'fin'
INTRUSA, DESPEJADO = 'intrusa', 'despejado'
REINTENTAR, SALTAR = 'reintentar', 'saltar'
SIN_FOTO = 'sin_foto'
HECHO = 'hecho'


def log():
    return YasminNode.get_instance().get_logger()


def agregar_incidencia(blackboard, incidencia):
    incidencias = blackboard['incidencias']
    incidencias.append(incidencia)
    blackboard['incidencias'] = incidencias


def actualizar_incidencia(blackboard, campo, valor):
    incidencias = blackboard['incidencias']
    incidencias[-1][campo] = valor
    blackboard['incidencias'] = incidencias


# ---------------------------------------------------------------------------
# Estados
# ---------------------------------------------------------------------------
class NavegarA(ActionState):
    """Navega al punto guardado en blackboard[clave] ({'x','y','yaw', ...}).

    La misma clase sirve para IR_A_WAYPOINT, IR_A_ZONA y VOLVER: lo único que cambia
    es de qué variable del blackboard sale el destino.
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
    """Se queda escuchando al detector durante 'tiempo' segundos.

    -> INTRUSA   si ve una fruta no esperada en este waypoint (y no gestionada ya).
                 Deja en el blackboard 'fruta_intrusa', 'zona_destino' y la incidencia.
    -> DESPEJADO si pasa el tiempo sin ver nada fuera de sitio.

    Como EsperarRojo en buscar_rojo: la suscripción se crea al entrar y se destruye al
    salir, así que las frutas vistas mientras el robot va o vuelve de una zona no cuentan.
    """

    def __init__(self, tiempo: float, asentamiento: float):
        super().__init__([INTRUSA, DESPEJADO, CANCEL])
        self.nodo = YasminNode.get_instance()
        self.tiempo = tiempo
        self.asentamiento = asentamiento   # s que se ignoran al llegar (la imagen aún "se mueve")
        self.encontrada = Event()

    def execute(self, blackboard):
        wp = blackboard['wp_actual']
        self.esperadas = set(wp['frutas_esperadas'])
        self.gestionadas = set(blackboard['gestionadas'].get(wp['nombre'], []))
        self.zonas = blackboard['zonas']
        self.intrusa = None
        self.t_inicio = time.monotonic()
        self.encontrada.clear()
        log().info(f'Observando {wp["nombre"]} (esperadas: {sorted(self.esperadas)})')

        sub = self.nodo.create_subscription(String, TOPIC_FRUTAS, self.detector_cb, 10)
        try:
            self.encontrada.wait(timeout=self.tiempo)   # bloquea el estado, no el nodo
        finally:
            self.nodo.destroy_subscription(sub)

        # El blackboard se modifica leyendo, cambiando y volviendo a escribir: no
        # contéis con que mutar "en el sitio" un objeto del blackboard se conserve.
        gestionadas = blackboard['gestionadas']
        gestionadas[wp['nombre']] = sorted(self.gestionadas)
        blackboard['gestionadas'] = gestionadas

        if self.is_canceled():
            return CANCEL
        if self.intrusa is None:
            log().info(f'{wp["nombre"]}: todo en orden')
            return DESPEJADO

        fruta = self.intrusa
        blackboard['fruta_intrusa'] = fruta
        blackboard['zona_destino'] = dict(self.zonas[fruta], nombre=f'zona de {fruta}')
        agregar_incidencia(blackboard, nueva_incidencia(wp, fruta, self.zonas[fruta]))
        log().warn(f'¡{fruta} fuera de sitio en {wp["nombre"]}!')
        return INTRUSA

    def detector_cb(self, msg):
        if self.encontrada.is_set() or time.monotonic() - self.t_inicio < self.asentamiento:
            return
        fruta = buscar_intrusa(parsear_frutas(msg.data), self.esperadas, self.gestionadas)
        if fruta is None:
            return
        self.gestionadas.add(fruta)           # no volver a reaccionar a esta fruta aquí
        if fruta not in self.zonas:
            log().warn(f'{fruta} fuera de sitio pero no tiene zona en la misión: se ignora')
            return
        self.intrusa = fruta
        self.encontrada.set()

    def cancel_state(self):
        self.encontrada.set()                 # para poder salir con Ctrl-C
        super().cancel_state()


class HacerFoto(ServiceState):
    def __init__(self):
        super().__init__(Trigger, SRV_FOTO, self.crear_peticion,
                         outcomes=[SIN_FOTO], response_handler=self.respuesta)

    def crear_peticion(self, blackboard):
        return Trigger.Request()

    def respuesta(self, blackboard, respuesta):
        if not respuesta.success:
            log().warn(f'Sin foto: {respuesta.message}')
            return SIN_FOTO
        actualizar_incidencia(blackboard, 'foto', respuesta.message)
        return SUCCEED


# ---- Estados "de cálculo": funciones para CbState ----
def siguiente_waypoint(blackboard):
    if blackboard['indice'] >= len(blackboard['ruta']):
        blackboard['vuelta'] += 1
        vueltas = blackboard['vueltas']
        if 0 < vueltas <= blackboard['vuelta']:       # vueltas = 0 -> patrulla infinita
            return FIN
        log().info(f'Empieza la vuelta {blackboard["vuelta"] + 1}')
        blackboard['indice'] = 0
    blackboard['wp_actual'] = blackboard['ruta'][blackboard['indice']]
    blackboard['intentos'] = 0
    return NAVEGAR


def avanzar(blackboard):
    blackboard['indice'] += 1
    return HECHO


def comprobar_intentos(blackboard):
    blackboard['intentos'] += 1
    if blackboard['intentos'] < blackboard['max_intentos']:
        log().warn(f'No se llegó a {blackboard["wp_actual"]["nombre"]}, reintentando')
        return REINTENTAR
    log().error(f'{blackboard["wp_actual"]["nombre"]} inalcanzable: se salta')
    blackboard['indice'] += 1
    return SALTAR


def anotar(estado):
    """Fabrica una función para CbState que apunta el resultado de la última incidencia."""
    def cb(blackboard):
        actualizar_incidencia(blackboard, 'estado', estado)
        return HECHO
    return cb


# ---------------------------------------------------------------------------
# Montar la máquina
# ---------------------------------------------------------------------------
def crear_maquina(tiempo_observacion, asentamiento):
    sm = StateMachine(outcomes=['completada', 'cancelada'], handle_sigint=True)

    sm.add_state('SIGUIENTE_WAYPOINT', CbState([NAVEGAR, FIN], siguiente_waypoint),
                 transitions={NAVEGAR: 'IR_A_WAYPOINT', FIN: 'completada'})
    sm.add_state('IR_A_WAYPOINT', NavegarA('wp_actual'),
                 transitions={SUCCEED: 'OBSERVAR', ABORT: 'COMPROBAR_INTENTOS',
                              CANCEL: 'cancelada'})
    sm.add_state('COMPROBAR_INTENTOS', CbState([REINTENTAR, SALTAR], comprobar_intentos),
                 transitions={REINTENTAR: 'IR_A_WAYPOINT', SALTAR: 'SIGUIENTE_WAYPOINT'})
    sm.add_state('OBSERVAR', Observar(tiempo_observacion, asentamiento),
                 transitions={INTRUSA: 'HACER_FOTO', DESPEJADO: 'AVANZAR',
                              CANCEL: 'cancelada'})
    sm.add_state('AVANZAR', CbState([HECHO], avanzar),
                 transitions={HECHO: 'SIGUIENTE_WAYPOINT'})

    # --- Gestión de la fruta intrusa ---
    # Si la foto falla seguimos igual: la foto es "deseable", llevarla a su zona es la tarea
    sm.add_state('HACER_FOTO', HacerFoto(),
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
    p = lambda n: nodo.get_parameter(n).value  # noqa: E731

    mision = cargar_mision(p('mision') or mision_por_defecto())
    for fruta in sorted(frutas_sin_zona(mision)):
        nodo.get_logger().warn(f'La fruta "{fruta}" no tiene zona definida')

    sm = crear_maquina(p('tiempo_observacion'), p('asentamiento'))

    blackboard = Blackboard()
    blackboard['ruta'] = mision['ruta']
    blackboard['zonas'] = mision['zonas']
    blackboard['vueltas'] = mision['vueltas']
    blackboard['vuelta'] = 0
    blackboard['indice'] = 0
    blackboard['intentos'] = 0
    blackboard['max_intentos'] = p('max_intentos')
    blackboard['gestionadas'] = {}       # waypoint -> lista de frutas ya gestionadas allí
    blackboard['incidencias'] = []

    YasminViewerPub(sm, 'PATRULLA_FRUTAS')   # ros2 run yasmin_viewer yasmin_viewer_node

    try:
        resultado = sm(blackboard)
        nodo.get_logger().info(f'Misión terminada: {resultado}')
    except Exception as e:                 # Ctrl-C con handle_sigint=True acaba aquí
        nodo.get_logger().warn(f'Misión interrumpida: {e}')
    finally:
        # Pase lo que pase, guardamos lo que se haya encontrado hasta ahora
        incidencias = blackboard['incidencias']
        ruta = guardar_informe(incidencias, p('carpeta_informes'))
        nodo.get_logger().info(f'{len(incidencias)} incidencias. Informe: {ruta}')
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
