"""Sustituto del detector YOLO para probar la misión en el simulador.

mvsim no renderiza frutas reconocibles por YOLO, así que este nodo "finge" ser el
detector: lee las posiciones (y cantidades) de 'frutas_simuladas' del fichero de misión, mira dónde
está el robot (TF map -> base_link, es decir, lo que estima AMCL) y publica en el
MISMO topic y con el MISMO formato que detector_frutas las frutas que caen dentro de
un cono delante del robot, con su cantidad: 'manzana:3,platano:1'.

Como la interfaz es idéntica, los coordinadores (FSM y BT) no saben con cuál de los
dos detectores están hablando. Es otra ventaja de repartir la tarea en nodos: se puede
sustituir una pieza por una "de mentira" para probar el resto.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .comun import TOPIC_FRUTAS, cargar_mision, frutas_a_texto, mision_por_defecto
from .logica import conteo_visible


class DetectorSimulado(Node):
    def __init__(self):
        super().__init__('detector_simulado')
        self.declare_parameter('mision', '')
        self.declare_parameter('frame_mapa', 'map')
        self.declare_parameter('frame_robot', 'base_link')
        self.declare_parameter('distancia_max', 2.5)       # m
        self.declare_parameter('campo_vision', 60.0)       # grados (total)
        self.declare_parameter('frecuencia', 5.0)

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        fichero = p('mision') or mision_por_defecto()
        self.frutas = cargar_mision(fichero)['frutas_simuladas']
        self.frame_mapa, self.frame_robot = p('frame_mapa'), p('frame_robot')
        self.distancia_max = p('distancia_max')
        self.campo_vision = math.radians(p('campo_vision'))
        self.get_logger().info(f'{len(self.frutas)} frutas simuladas cargadas de {fichero}')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(String, TOPIC_FRUTAS, 10)
        self.create_timer(1.0 / p('frecuencia'), self.publicar)

    def publicar(self):
        try:
            t = self.tf_buffer.lookup_transform(self.frame_mapa, self.frame_robot, Time())
        except TransformException:
            # Sin localización no sabemos qué vería el robot: mejor no publicar nada
            # (igual que el detector real si no le llegan imágenes)
            self.get_logger().warn('Sin TF map->base_link. ¿Habéis fijado la pose inicial?',
                                   throttle_duration_sec=5.0)
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        conteo = conteo_visible(t.transform.translation.x, t.transform.translation.y, yaw,
                                self.frutas, self.distancia_max, self.campo_vision)
        self.pub.publish(String(data=frutas_a_texto(conteo)))


def main():
    rclpy.init()
    nodo = DetectorSimulado()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
