"""Nodo de PERCEPCIÓN: detecta frutas con YOLO y dice continuamente cuáles ve.

Publica:
  /detector_frutas/frutas   (std_msgs/String)  frutas confirmadas Y CUÁNTAS hay de cada una,
                            p.ej. 'manzana:3,platano:1'.
                            Se publica en CADA imagen procesada, también '' si no hay nada,
                            para que quien escucha distinga "no hay fruta" de "el detector no va".
  /detector_frutas/anotada  (sensor_msgs/Image) imagen con las cajas, para depurar con rqt_image_view.

Decisiones de diseño (las mismas que en detector_rojo):
  * El callback de la imagen SOLO guarda la última imagen. YOLO se ejecuta en un timer a
    'frecuencia' Hz. Así una inferencia lenta no bloquea nada ni se acumulan imágenes viejas.
  * Una fruta solo se da por vista si aparece en 'frames_confirmacion' imágenes seguidas
    (filtra falsos positivos de un solo frame). Su cantidad es la MEDIANA del número de
    cajas en esos frames, así un frame en que YOLO cuenta una de más o de menos no cuenta.
  * Las cajas pequeñas (< 'area_minima' píxeles) se descartan: son frutas lejanas, de otra
    estantería, que no nos interesan.
  * El detector NO sabe nada de la misión: no sabe qué fruta "debería" haber. Eso lo decide
    el coordinador. Así este nodo se puede reutilizar en cualquier otra tarea.

Requiere ultralytics (ver README). El modelo yolov8n.pt (COCO) ya reconoce apple, banana y orange.
"""
from collections import deque

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .comun import TOPIC_ANOTADA, TOPIC_CAMARA, TOPIC_FRUTAS, frutas_a_texto
from .logica import confirmar_conteo, traducir


class DetectorFrutas(Node):
    def __init__(self):
        super().__init__('detector_frutas')
        self.declare_parameter('topic_imagen', TOPIC_CAMARA)
        self.declare_parameter('modelo', 'yolov8n.pt')
        self.declare_parameter('clases', ['apple', 'banana', 'orange'])   # nombres del modelo
        self.declare_parameter('confianza_minima', 0.5)
        self.declare_parameter('area_minima', 1500)        # píxeles de la caja
        self.declare_parameter('frames_confirmacion', 3)
        self.declare_parameter('frecuencia', 5.0)          # inferencias por segundo
        self.declare_parameter('dispositivo', 'cpu')       # 'cpu' o '0' para la GPU

        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.confianza = p('confianza_minima')
        self.area_minima = p('area_minima')
        self.frames_confirmacion = p('frames_confirmacion')
        self.dispositivo = p('dispositivo')

        try:
            from ultralytics import YOLO
        except ImportError:
            self.get_logger().fatal(
                'No está instalado ultralytics (pip install ultralytics). '
                'Para probar sin YOLO usad el nodo detector_simulado.')
            raise SystemExit(1)

        self.modelo = YOLO(p('modelo'))
        nombres = self.modelo.names                     # {id: 'banana', ...}
        self.ids_clases = [i for i, n in nombres.items() if n in p('clases')]
        if not self.ids_clases:
            self.get_logger().fatal(f'Ninguna de las clases {p("clases")} está en el modelo')
            raise SystemExit(1)
        self.get_logger().info(
            'Detectando: ' + ', '.join(f'{nombres[i]}→{traducir(nombres[i])}' for i in self.ids_clases))

        self.bridge = CvBridge()
        self.ultima_imagen = None
        self.historial = deque(maxlen=max(1, self.frames_confirmacion))   # conteos por frame

        self.create_subscription(Image, p('topic_imagen'), self.imagen_cb, qos_profile_sensor_data)
        self.pub_frutas = self.create_publisher(String, TOPIC_FRUTAS, 10)
        self.pub_anotada = self.create_publisher(Image, TOPIC_ANOTADA, 1)
        self.create_timer(1.0 / p('frecuencia'), self.procesar)

    def imagen_cb(self, msg):
        self.ultima_imagen = msg                        # nada más: rápido

    def procesar(self):
        if self.ultima_imagen is None:                  # sin imagen nueva no se repite inferencia
            return
        msg, self.ultima_imagen = self.ultima_imagen, None
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        resultado = self.modelo(img, classes=self.ids_clases, conf=self.confianza,
                                device=self.dispositivo, verbose=False)[0]

        conteo = {}                                     # fruta -> nº de cajas cercanas
        for caja in resultado.boxes:
            x1, y1, x2, y2 = (int(v) for v in caja.xyxy[0].tolist())
            fruta = traducir(resultado.names[int(caja.cls)])
            cerca = (x2 - x1) * (y2 - y1) >= self.area_minima
            if cerca:
                conteo[fruta] = conteo.get(fruta, 0) + 1
            color = (0, 255, 0) if cerca else (128, 128, 128)   # gris = descartada por lejana
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            cv2.putText(img, f'{fruta} {float(caja.conf):.2f}', (x1, max(y1 - 6, 12)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        # Confirmación temporal: la fruta tiene que estar en los N últimos frames
        self.historial.append(conteo)
        confirmadas = confirmar_conteo(self.historial, self.frames_confirmacion)

        # Resumen arriba a la izquierda (también sale en las fotos del fotógrafo)
        resumen = '  '.join(f'{f} x{n}' for f, n in sorted(confirmadas.items())) or 'sin frutas'
        cv2.putText(img, resumen, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(img, resumen, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)

        self.pub_frutas.publish(String(data=frutas_a_texto(confirmadas)))
        anotada = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        anotada.header = msg.header
        self.pub_anotada.publish(anotada)


def main():
    rclpy.init()
    nodo = DetectorFrutas()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
