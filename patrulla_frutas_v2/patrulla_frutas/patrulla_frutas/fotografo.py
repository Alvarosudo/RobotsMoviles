"""Nodo de ACCIÓN PUNTUAL: guarda en disco la última imagen recibida.

Servicio /fotografo/hacer_foto (std_srvs/Trigger). En la respuesta, 'message' lleva la
ruta del fichero guardado (o el motivo del fallo), y el coordinador la apunta en el informe.

Por defecto el launch le conecta la imagen ANOTADA del detector, así la foto de la
incidencia ya lleva dibujada la caja de la fruta intrusa.
"""
import os
from datetime import datetime

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from .comun import CARPETA_FOTOS, SRV_FOTO, TOPIC_CAMARA


class Fotografo(Node):
    def __init__(self):
        super().__init__('fotografo')
        self.declare_parameter('topic_imagen', TOPIC_CAMARA)
        self.declare_parameter('carpeta', CARPETA_FOTOS)
        self.carpeta = os.path.expanduser(self.get_parameter('carpeta').value)
        os.makedirs(self.carpeta, exist_ok=True)

        self.bridge = CvBridge()
        self.ultima = None
        topic = self.get_parameter('topic_imagen').value
        self.create_subscription(Image, topic, self.imagen_cb, qos_profile_sensor_data)
        self.create_service(Trigger, SRV_FOTO, self.hacer_foto)
        self.get_logger().info(f'Fotos de {topic} en {self.carpeta}')

    def imagen_cb(self, msg):
        self.ultima = msg

    def hacer_foto(self, _peticion, respuesta):
        if self.ultima is None:
            respuesta.success = False
            respuesta.message = 'No ha llegado ninguna imagen'
            return respuesta
        img = self.bridge.imgmsg_to_cv2(self.ultima, desired_encoding='bgr8')
        ruta = os.path.join(self.carpeta, datetime.now().strftime('foto_%Y%m%d_%H%M%S_%f.jpg'))
        respuesta.success = bool(cv2.imwrite(ruta, img))
        respuesta.message = ruta if respuesta.success else f'No se pudo escribir {ruta}'
        self.get_logger().info(respuesta.message)
        return respuesta


def main():
    rclpy.init()
    nodo = Fotografo()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
