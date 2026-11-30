"""Coordinador con BEHAVIOR TREE (py_trees / py_trees_ros 2.x).

Misma tarea que fsm_yasmin.py. El árbol se construye a partir del fichero de misión:
cada waypoint es una rama, así que añadir un waypoint no obliga a tocar ninguna
"transición".

Raíz (Parallel, termina cuando termina Misión)
├── Frutas → BB                       copia el topic del detector al blackboard
└── Vueltas (Repeat)
    └── Ruta (Sequence)
        ├── WP estanteria_manzanas (Selector)
        │   ├── Visitar (Sequence)
        │   │   ├── Reintentar x3 ── Ir a estanteria_manzanas      (acción Nav2)
        │   │   └── Hasta despejar (FailureIsSuccess)
        │   │       └── Repetir (Repeat)
        │   │           └── Gestionar intrusa (Sequence)
        │   │               ├── Observar         SUCCESS = intrusa, FAILURE = todo en orden
        │   │               ├── Foto (opcional)
        │   │               ├── Llevar a zona    (Selector: ir + anotar | anotar fallo)
        │   │               └── Volver           (acción Nav2 al waypoint)
        │   └── Saltar (Success)               si el waypoint es inalcanzable
        ├── WP estanteria_platanos ...
        └── ...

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

from .comun import (ACCION_NAV, CARPETA_INFORMES, SRV_FOTO, TOPIC_FRUTAS,
                    buscar_intrusa, cargar_mision, frutas_sin_zona,
                    guardar_informe, mision_por_defecto, nueva_incidencia,
                    parsear_frutas, pose_de)


def goal_nav(punto):
    goal = NavigateToPose.Goal()
    goal.pose = pose_de(punto)
    return goal


# ---------------------------------------------------------------------------
# Behaviours propios
# ---------------------------------------------------------------------------
class Observar(py_trees.behaviour.Behaviour):
    """Mira el blackboard durante 'tiempo' segundos.

    SUCCESS -> hay una fruta intrusa (deja el goal de su zona en 'goal_zona')
    FAILURE -> ha pasado el tiempo y todo está en orden
    RUNNING -> sigue mirando

    Cada waypoint tiene su propia instancia, así que el conjunto 'gestionadas'
    (frutas a las que ya se ha reaccionado aquí) vive dentro del behaviour.
    """

    def __init__(self, name, wp, zonas, incidencias, tiempo, asentamiento):
        super().__init__(name)
        self.wp, self.zonas, self.incidencias = wp, zonas, incidencias
        self.esperadas = set(wp['frutas_esperadas'])
        self.gestionadas = set()
        self.tiempo, self.asentamiento = tiempo, asentamiento
        self.bb = self.attach_blackboard_client(name=name)
        self.bb.register_key('frutas_vistas', access=Access.READ)
        self.bb.register_key('goal_zona', access=Access.WRITE)

    def initialise(self):                       # cada vez que empieza a observar
        self.t_inicio = time.monotonic()
        self.feedback_message = f'esperadas: {sorted(self.esperadas)}'

    def update(self):                           # en cada tick
        t = time.monotonic() - self.t_inicio
        if t < self.asentamiento:
            return Status.RUNNING
        fruta = buscar_intrusa(parsear_frutas(self.bb.frutas_vistas),
                               self.esperadas, self.gestionadas)
        if fruta is not None:
            self.gestionadas.add(fruta)
            if fruta not in self.zonas:
                self.logger.warning(f'{fruta} fuera de sitio pero sin zona: se ignora')
                return Status.RUNNING
            self.bb.goal_zona = goal_nav(self.zonas[fruta])
            self.incidencias.append(nueva_incidencia(self.wp, fruta, self.zonas[fruta]))
            self.feedback_message = f'¡{fruta} fuera de sitio!'
            self.logger.warning(f'¡{fruta} fuera de sitio en {self.wp["nombre"]}!')
            return Status.SUCCESS
        if t >= self.tiempo:
            self.feedback_message = 'todo en orden'
            return Status.FAILURE
        return Status.RUNNING


class Anotar(py_trees.behaviour.Behaviour):
    """Escribe un campo en la última incidencia. Si se da 'clave_respuesta', el valor es
    el 'message' de la respuesta de servicio guardada en el blackboard (la ruta de la foto)."""

    def __init__(self, name, incidencias, campo, valor=None, clave_respuesta=None):
        super().__init__(name)
        self.incidencias, self.campo, self.valor = incidencias, campo, valor
        self.clave_respuesta = clave_respuesta
        if clave_respuesta:
            self.bb = self.attach_blackboard_client(name=name)
            self.bb.register_key(clave_respuesta, access=Access.READ)

    def update(self):
        if not self.incidencias:
            return Status.FAILURE
        if self.clave_respuesta:
            respuesta = self.bb.get(self.clave_respuesta)
            if respuesta is None or not respuesta.success:
                return Status.FAILURE
            self.incidencias[-1][self.campo] = respuesta.message
        else:
            self.incidencias[-1][self.campo] = self.valor
        return Status.SUCCESS


# ---------------------------------------------------------------------------
# Construcción del árbol
# ---------------------------------------------------------------------------
def ir_a(nombre, punto):
    return py_trees_ros.action_clients.FromConstant(
        name=nombre, action_type=NavigateToPose, action_name=ACCION_NAV,
        action_goal=goal_nav(punto))


def rama_waypoint(wp, zonas, incidencias, cfg):
    n = wp['nombre']

    hacer_foto = py_trees_ros.service_clients.FromConstant(
        name='Hacer foto', service_type=Trigger, service_name=SRV_FOTO,
        service_request=Trigger.Request(), key_response=f'foto_{n}')
    foto = py_trees.decorators.FailureIsSuccess(          # la foto no es imprescindible
        name='Foto (opcional)',
        child=py_trees.composites.Sequence('Foto', memory=True, children=[
            hacer_foto, Anotar('Anotar foto', incidencias, 'foto', clave_respuesta=f'foto_{n}')]))

    ir_zona = py_trees_ros.action_clients.FromBlackboard(
        name='Ir a zona', action_type=NavigateToPose, action_name=ACCION_NAV, key='goal_zona')
    llevar = py_trees.composites.Selector('Llevar a zona', memory=True, children=[
        py_trees.composites.Sequence('Ir y anotar', memory=True, children=[
            ir_zona, Anotar('En zona', incidencias, 'estado', 'llevada_a_zona')]),
        Anotar('Zona inalcanzable', incidencias, 'estado', 'zona_inalcanzable'),
    ])

    gestionar = py_trees.composites.Sequence('Gestionar intrusa', memory=True, children=[
        Observar(f'Observar {n}', wp, zonas, incidencias,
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
        py_trees.composites.Sequence(f'Visitar {n}', memory=True, children=[nav, hasta_despejar]),
        py_trees.behaviours.Success(name='Saltar'),   # inalcanzable: seguimos con la ruta
    ])


def crear_arbol(mision, incidencias, cfg):
    frutas_a_bb = py_trees_ros.subscribers.ToBlackboard(
        name='Frutas → BB', topic_name=TOPIC_FRUTAS, topic_type=String,
        qos_profile=py_trees_ros.utilities.qos_profile_unlatched(),
        blackboard_variables={'frutas_vistas': 'data'},
        initialise_variables={'frutas_vistas': ''},
        clearing_policy=py_trees.common.ClearingPolicy.NEVER)

    ruta = py_trees.composites.Sequence('Ruta', memory=True, children=[
        rama_waypoint(wp, mision['zonas'], incidencias, cfg) for wp in mision['ruta']])
    # num_success = -1 -> repetir indefinidamente (vueltas: 0 en el YAML)
    vueltas = mision['vueltas'] if mision['vueltas'] > 0 else -1
    mision_bt = py_trees.decorators.Repeat('Vueltas', child=ruta, num_success=vueltas)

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
    p = lambda n: nodo.get_parameter(n).value  # noqa: E731
    cfg = {k: p(k) for k in ('tiempo_observacion', 'asentamiento', 'max_intentos', 'max_intrusas')}

    mision = cargar_mision(p('mision') or mision_por_defecto())
    for fruta in sorted(frutas_sin_zona(mision)):
        nodo.get_logger().warn(f'La fruta "{fruta}" no tiene zona definida')

    incidencias = []
    arbol = py_trees_ros.trees.BehaviourTree(crear_arbol(mision, incidencias, cfg))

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
        nodo.get_logger().info(f'Misión terminada: {arbol.root.status}')
    except KeyboardInterrupt:
        nodo.get_logger().warn('Ctrl-C: parando el árbol')
        arbol.root.stop(Status.INVALID)            # llama a terminate(): cancela el goal de Nav2
        for _ in range(10):                        # dar tiempo a que salga la cancelación
            rclpy.spin_once(nodo, timeout_sec=0.05)
    finally:
        ruta = guardar_informe(incidencias, p('carpeta_informes'))
        nodo.get_logger().info(f'{len(incidencias)} incidencias. Informe: {ruta}')
        arbol.shutdown()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
