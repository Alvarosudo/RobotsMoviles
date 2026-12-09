"""Coordinador con BEHAVIOR TREE (py_trees / py_trees_ros 2.x).

Misma tarea que fsm_yasmin.py (barrido contando frutas + reposición simulada).
El árbol del barrido se construye a partir del fichero de misión: cada waypoint es
una rama, así que añadir un waypoint no obliga a tocar ninguna "transición".

Raíz (Parallel, termina cuando termina Vueltas)
├── Frutas → BB                       copia el topic del detector al blackboard
└── Vueltas (Repeat)
    └── Vuelta (Sequence)
        ├── Nueva vuelta                          (apunta la vuelta en el inventario)
        ├── Barrido (Sequence)
        │   ├── WP estanteria_manzanas (Selector)
        │   │   ├── Visitar (Sequence)
        │   │   │   ├── Empezar visita            (inventario: "revisando ...")
        │   │   │   ├── Reintentar x3 ── Ir a estanteria_manzanas      (acción Nav2)
        │   │   │   └── Hasta despejar (FailureIsSuccess)
        │   │   │       └── Repetir (Repeat)
        │   │   │           └── Gestionar intrusa (Sequence)
        │   │   │               ├── Observar      cuenta frutas; SUCCESS = intrusa, FAILURE = en orden
        │   │   │               ├── Foto (opcional)
        │   │   │               ├── Llevar a zona (Selector: ir + anotar | anotar fallo)
        │   │   │               └── Volver        (acción Nav2 al waypoint)
        │   │   └── Inalcanzable                  (inventario) si no se llega
        │   └── WP ...
        └── Reposición (Sequence)                 solo hace algo tras el PRIMER barrido
            ├── Preparar plan                     calcula qué falta y dónde
            └── Hasta terminar (FailureIsSuccess)
                └── Pasos (Repeat)
                    └── Paso (Sequence)
                        ├── Siguiente paso        FAILURE si no quedan pasos
                        └── Ir (Selector)
                            ├── Ir a paso (FromBlackboard) + Paso hecho
                            └── Paso fallido

ros2 run patrulla_frutas bt_pytrees --ros-args -p mision:=/ruta/a/mision.yaml
"""
import time

import py_trees
import py_trees_ros
import rclpy
from nav2_msgs.action import NavigateToPose
from py_trees.common import Access, Status
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .comun import (ACCION_NAV, CARPETA_INFORMES, FICHERO_INVENTARIO, SRV_FOTO,
                    TOPIC_FRUTAS, Inventario, PlanReposicion, buscar_intrusa,
                    cargar_mision, frutas_sin_zona, guardar_informe, max_conteo,
                    mision_por_defecto, parsear_conteo, pose_de)


def goal_nav(punto):
    goal = NavigateToPose.Goal()
    goal.pose = pose_de(punto)
    return goal


# ---------------------------------------------------------------------------
# Behaviours propios
# ---------------------------------------------------------------------------
class Observar(py_trees.behaviour.Behaviour):
    """Mira el blackboard durante 'tiempo' segundos y CUENTA las frutas de la cesta.

    SUCCESS -> hay una fruta intrusa (deja el goal de su zona en 'goal_zona')
    FAILURE -> ha pasado el tiempo y todo está en orden
    RUNNING -> sigue mirando
    Al terminar (con SUCCESS o FAILURE) apunta el conteo en el inventario.

    Cada waypoint tiene su propia instancia, así que el conjunto 'gestionadas'
    (frutas a las que ya se ha reaccionado aquí) vive dentro del behaviour.
    """

    def __init__(self, name, wp, zonas, inv, tiempo, asentamiento):
        super().__init__(name)
        self.wp, self.zonas, self.inv = wp, zonas, inv
        self.esperadas = set(wp['frutas_esperadas'])
        self.gestionadas = set()
        self.tiempo, self.asentamiento = tiempo, asentamiento
        self.bb = self.attach_blackboard_client(name=name)
        self.bb.register_key('frutas_vistas', access=Access.READ)
        self.bb.register_key('goal_zona', access=Access.WRITE)

    def initialise(self):                       # cada vez que empieza a observar
        self.t_inicio = time.monotonic()
        self.conteo = {}
        self.feedback_message = f'esperadas: {sorted(self.esperadas)}'

    def update(self):                           # en cada tick
        t = time.monotonic() - self.t_inicio
        if t < self.asentamiento:
            return Status.RUNNING
        conteo = parsear_conteo(self.bb.frutas_vistas)
        self.conteo = max_conteo(self.conteo, conteo)
        fruta = buscar_intrusa(set(conteo), self.esperadas, self.gestionadas)
        if fruta is not None:
            self.gestionadas.add(fruta)
            if fruta not in self.zonas:
                self.logger.warning(f'{fruta} fuera de sitio pero sin zona')
                self.inv.nueva_incidencia(self.wp, fruta, None)
                return Status.RUNNING
            self.bb.goal_zona = goal_nav(self.zonas[fruta])
            self.inv.registrar_observacion(self.wp['nombre'], self.conteo)
            self.inv.nueva_incidencia(self.wp, fruta, self.zonas[fruta])
            self.feedback_message = f'¡{fruta} fuera de sitio!'
            self.logger.warning(f'¡{fruta} fuera de sitio en {self.wp["nombre"]}!')
            return Status.SUCCESS
        if t >= self.tiempo:
            self.inv.registrar_observacion(self.wp['nombre'], self.conteo)
            self.feedback_message = f'en orden: {self.conteo or "sin frutas"}'
            return Status.FAILURE
        self.feedback_message = f'contando: {self.conteo or "nada"}'
        return Status.RUNNING


class Accion(py_trees.behaviour.Behaviour):
    """Ejecuta una función instantánea (apuntar en el inventario, avanzar el plan...) y
    devuelve SUCCESS. Es el equivalente a un CbState de YASMIN."""

    def __init__(self, name, funcion):
        super().__init__(name)
        self.funcion = funcion

    def update(self):
        self.funcion()
        return Status.SUCCESS


class AnotarFoto(py_trees.behaviour.Behaviour):
    """Apunta en la última incidencia la ruta de la foto (respuesta del servicio)."""

    def __init__(self, name, inv, clave_respuesta):
        super().__init__(name)
        self.inv, self.clave = inv, clave_respuesta
        self.bb = self.attach_blackboard_client(name=name)
        self.bb.register_key(clave_respuesta, access=Access.READ)

    def update(self):
        respuesta = self.bb.get(self.clave)
        if respuesta is None or not respuesta.success:
            return Status.FAILURE
        self.inv.actualizar_incidencia('foto', respuesta.message)
        return Status.SUCCESS


class SiguientePaso(py_trees.behaviour.Behaviour):
    """Saca el siguiente paso del plan de reposición y deja su goal en 'goal_paso'.
    FAILURE cuando no quedan pasos (eso termina el Repeat de la reposición)."""

    def __init__(self, name, plan):
        super().__init__(name)
        self.plan = plan
        self.bb = self.attach_blackboard_client(name=name)
        self.bb.register_key('goal_paso', access=Access.WRITE)

    def update(self):
        paso = self.plan.siguiente()
        if paso is None:
            self.feedback_message = 'no quedan pasos'
            return Status.FAILURE
        self.bb.goal_paso = goal_nav(paso['punto'])
        self.feedback_message = f'{paso["tipo"]} {paso["cantidad"]} {paso["fruta"]}'
        return Status.SUCCESS


# ---------------------------------------------------------------------------
# Construcción del árbol
# ---------------------------------------------------------------------------
def ir_a(nombre, punto):
    return py_trees_ros.action_clients.FromConstant(
        name=nombre, action_type=NavigateToPose, action_name=ACCION_NAV,
        action_goal=goal_nav(punto))


def rama_waypoint(wp, zonas, inv, cfg):
    n = wp['nombre']

    hacer_foto = py_trees_ros.service_clients.FromConstant(
        name='Hacer foto', service_type=Trigger, service_name=SRV_FOTO,
        service_request=Trigger.Request(), key_response=f'foto_{n}')
    foto = py_trees.decorators.FailureIsSuccess(          # la foto no es imprescindible
        name='Foto (opcional)',
        child=py_trees.composites.Sequence('Foto', memory=True, children=[
            hacer_foto, AnotarFoto('Anotar foto', inv, f'foto_{n}')]))

    ir_zona = py_trees_ros.action_clients.FromBlackboard(
        name='Ir a zona', action_type=NavigateToPose, action_name=ACCION_NAV, key='goal_zona')
    llevar = py_trees.composites.Selector('Llevar a zona', memory=True, children=[
        py_trees.composites.Sequence('Ir y anotar', memory=True, children=[
            ir_zona,
            Accion('En zona', lambda: inv.actualizar_incidencia('estado', 'llevada_a_zona'))]),
        Accion('Zona inalcanzable',
               lambda: inv.actualizar_incidencia('estado', 'zona_inalcanzable')),
    ])

    gestionar = py_trees.composites.Sequence('Gestionar intrusa', memory=True, children=[
        Observar(f'Observar {n}', wp, zonas, inv,
                 cfg['tiempo_observacion'], cfg['asentamiento']),
        foto,
        llevar,
        ir_a(f'Volver a {n}', wp),
    ])
    # Repeat: mientras 'gestionar' tenga éxito, se vuelve a empezar (puede haber más
    # intrusas). Cuando Observar no ve nada devuelve FAILURE, Repeat falla y
    # FailureIsSuccess lo convierte en éxito: "waypoint despejado".
    hasta_despejar = py_trees.decorators.FailureIsSuccess(
        name='Hasta despejar',
        child=py_trees.decorators.Repeat('Repetir', child=gestionar,
                                         num_success=cfg['max_intrusas']))

    nav = py_trees.decorators.Retry(f'Reintentar x{cfg["max_intentos"]}',
                                    child=ir_a(f'Ir a {n}', wp),
                                    num_failures=cfg['max_intentos'])
    return py_trees.composites.Selector(f'WP {n}', memory=True, children=[
        py_trees.composites.Sequence(f'Visitar {n}', memory=True, children=[
            Accion('Empezar visita', lambda: inv.empezar_visita(n)),
            nav,
            hasta_despejar]),
        # inalcanzable: se apunta y seguimos con la ruta
        Accion('Inalcanzable', lambda: inv.marcar_inalcanzable(n)),
    ])


def rama_reposicion(plan):
    """Recorre los pasos del plan (ir al almacén, ir a cada cesta). Si un paso falla se
    apunta y se sigue; si falla el almacén, plan.terminar(False) cancela sus entregas."""
    ir_paso = py_trees_ros.action_clients.FromBlackboard(
        name='Ir a paso', action_type=NavigateToPose, action_name=ACCION_NAV, key='goal_paso')
    paso = py_trees.composites.Sequence('Paso', memory=True, children=[
        SiguientePaso('Siguiente paso', plan),
        py_trees.composites.Selector('Ir', memory=True, children=[
            py_trees.composites.Sequence('Ir y anotar', memory=True, children=[
                ir_paso, Accion('Paso hecho', lambda: plan.terminar(True))]),
            Accion('Paso fallido', lambda: plan.terminar(False)),
        ]),
    ])
    # num_success=-1: repetir hasta que SiguientePaso falle (no quedan pasos)
    pasos = py_trees.decorators.FailureIsSuccess(
        name='Hasta terminar',
        child=py_trees.decorators.Repeat('Pasos', child=paso, num_success=-1))
    # plan.preparar() solo calcula algo la primera vez: en vueltas posteriores el plan
    # queda vacío, SiguientePaso falla enseguida y la rama termina sin moverse
    return py_trees.composites.Sequence('Reposición', memory=True, children=[
        Accion('Preparar plan', plan.preparar), pasos])


def crear_arbol(mision, inv, plan, cfg):
    frutas_a_bb = py_trees_ros.subscribers.ToBlackboard(
        name='Frutas → BB', topic_name=TOPIC_FRUTAS, topic_type=String,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={'frutas_vistas': 'data'},
        initialise_variables={'frutas_vistas': ''},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER)

    barrido = py_trees.composites.Sequence('Barrido', memory=True, children=[
        rama_waypoint(wp, mision['zonas'], inv, cfg) for wp in mision['ruta']])
    vuelta = py_trees.composites.Sequence('Vuelta', memory=True, children=[
        Accion('Nueva vuelta', inv.nueva_vuelta), barrido, rama_reposicion(plan)])
    # num_success = -1 -> repetir indefinidamente (vueltas: 0 en el YAML)
    vueltas = mision['vueltas'] if mision['vueltas'] > 0 else -1
    mision_bt = py_trees.decorators.Repeat('Vueltas', child=vuelta, num_success=vueltas)

    return py_trees.composites.Parallel(
        'Raíz',
        policy=py_trees.common.ParallelPolicy.SuccessOnSelected([mision_bt], synchronise=False),
        children=[frutas_a_bb, mision_bt])


def main():
    # Sin el manejador de señales de rclpy: si no, Ctrl-C apaga ROS antes de que
    # podamos cancelar el goal de Nav2 y el robot seguiría navegando.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    nodo = rclpy.create_node('bt_patrulla_frutas')
    nodo.declare_parameter('mision', '')
    nodo.declare_parameter('tiempo_observacion', 6.0)
    nodo.declare_parameter('asentamiento', 1.0)
    nodo.declare_parameter('max_intentos', 3)
    nodo.declare_parameter('max_intrusas', 5)     # por visita a un waypoint
    nodo.declare_parameter('carpeta_informes', CARPETA_INFORMES)
    nodo.declare_parameter('fichero_inventario', FICHERO_INVENTARIO)
    p = lambda n: nodo.get_parameter(n).value  # noqa: E731
    cfg = {k: p(k) for k in ('tiempo_observacion', 'asentamiento', 'max_intentos', 'max_intrusas')}

    mision = cargar_mision(p('mision') or mision_por_defecto())
    for fruta in sorted(frutas_sin_zona(mision)):
        nodo.get_logger().warn(f'La fruta "{fruta}" no tiene zona/almacén definido')

    inv = Inventario(mision, p('fichero_inventario'))
    plan = PlanReposicion(mision, inv)
    nodo.get_logger().info(f'Inventario en tiempo real: {inv.fichero}')
    arbol = py_trees_ros.trees.BehaviourTree(crear_arbol(mision, inv, plan, cfg))

    # Imprimir el árbol solo cuando cambia algo (si no, la consola es ilegible)
    ultimo = {'texto': ''}

    def mostrar(tree):
        texto = py_trees.display.unicode_tree(tree.root, show_status=True)
        if texto != ultimo['texto']:
            ultimo['texto'] = texto
            print(texto, flush=True)
    arbol.add_post_tick_handler(mostrar)

    try:
        arbol.setup(node=nodo, timeout=15.0)       # espera a que existan servicios y acciones
        arbol.tick_tock(period_ms=100)             # 10 ticks por segundo
        while rclpy.ok() and arbol.root.status not in (Status.SUCCESS, Status.FAILURE):
            rclpy.spin_once(nodo, timeout_sec=0.1)
        inv.set_fase('misión terminada' if arbol.root.status == Status.SUCCESS
                     else f'misión terminada con {arbol.root.status}')
        nodo.get_logger().info(f'Misión terminada: {arbol.root.status}')
    except KeyboardInterrupt:
        nodo.get_logger().warn('Ctrl-C: parando el árbol')
        inv.set_fase('misión interrumpida (Ctrl-C)')
        arbol.root.stop(Status.INVALID)            # llama a terminate(): cancela el goal de Nav2
        for _ in range(10):                        # dar tiempo a que salga la cancelación
            rclpy.spin_once(nodo, timeout_sec=0.05)
    finally:
        copia = inv.guardar_copia()
        informe = guardar_informe(inv.incidencias, p('carpeta_informes'))
        nodo.get_logger().info(f'{len(inv.incidencias)} mal colocadas. Informe: {informe}. '
                               f'Inventario: {copia}')
        arbol.shutdown()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
