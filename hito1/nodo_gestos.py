import time
import urllib.request
from pathlib import Path

import cv2
import mediapipe as mp
import rclpy
from cv_bridge import CvBridge
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

GESTOS_CESTA = {
    1: "platano",
    2: "naranja",
    3: "manzana",
}

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]

MODELO_URL = (
    "https://storage.googleapis.com/mediapipe-models/"
    "hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task"
)


class NodoGestosMediaPipe(Node):
    def __init__(self):
        super().__init__("nodo_gestos_mediapipe")
        self.declare_parameter("image_topic", "/color/image_raw")
        self.declare_parameter("mostrar_video", True)

        image_topic = self.get_parameter("image_topic").get_parameter_value().string_value
        self.mostrar_video = self.get_parameter("mostrar_video").get_parameter_value().bool_value

        modelo_path = Path(__file__).resolve().parent / "hand_landmarker.task"
        if not modelo_path.exists():
            self.get_logger().warn("hand_landmarker.task no encontrado; intentando descargar...")
            try:
                urllib.request.urlretrieve(MODELO_URL, str(modelo_path))
            except Exception as e:
                raise RuntimeError(
                    f"Falta '{modelo_path}' y no hay Internet para descargarlo: {e}"
                ) from e

        base_options = mp_python.BaseOptions(model_asset_path=str(modelo_path))
        options = vision.HandLandmarkerOptions(
            base_options=base_options,
            running_mode=vision.RunningMode.IMAGE,
            num_hands=1,
            min_hand_detection_confidence=0.7,
            min_tracking_confidence=0.7,
        )
        self.detector = vision.HandLandmarker.create_from_options(options)

        self.bridge = CvBridge()
        self.sub_img = self.create_subscription(
            Image, image_topic, self.cb_imagen, qos_profile_sensor_data
        )
        self.pub_orden = self.create_publisher(String, "/orden_cesta", 10)

        self.ultimo_conteo = 0
        self.frames_estables = 0
        self.ultimo_envio = 0.0
        self.get_logger().info(
            f"MediaPipe escuchando en '{image_topic}': 1 dedo=platano, 2=naranja, 3=manzana"
        )

    def contar_dedos(self, lm) -> int:
        pares = [(8, 6), (12, 10), (16, 14)]
        return sum(1 for tip, pip in pares if lm[tip].y < lm[pip].y)

    def dibujar_mano(self, frame, lm):
        h, w, _ = frame.shape
        for i, j in HAND_CONNECTIONS:
            pt1 = (int(lm[i].x * w), int(lm[i].y * h))
            pt2 = (int(lm[j].x * w), int(lm[j].y * h))
            cv2.line(frame, pt1, pt2, (0, 255, 0), 2)
        for p in lm:
            cv2.circle(frame, (int(p.x * w), int(p.y * h)), 4, (0, 0, 255), -1)

    def cb_imagen(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        res = self.detector.detect(mp_image)

        conteo = 0
        if res.hand_landmarks:
            lm = res.hand_landmarks[0]
            self.dibujar_mano(frame, lm)
            conteo = self.contar_dedos(lm)

        if conteo in GESTOS_CESTA and conteo == self.ultimo_conteo:
            self.frames_estables += 1
        else:
            self.ultimo_conteo = conteo
            self.frames_estables = 1 if conteo in GESTOS_CESTA else 0

        if self.frames_estables >= 12 and (time.monotonic() - self.ultimo_envio) > 4.0:
            cesta = GESTOS_CESTA[conteo]
            orden = String()
            orden.data = cesta
            self.pub_orden.publish(orden)
            self.get_logger().info(f"Gesto confirmado ({conteo} dedos) -> Ir a cesta '{cesta}'")
            self.ultimo_envio = time.monotonic()
            self.frames_estables = 0

        if self.mostrar_video:
            etiqueta = f"Dedos: {conteo} ({GESTOS_CESTA.get(conteo, '-')})"
            cv2.putText(frame, etiqueta, (15, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
            cv2.imshow("MediaPipe - Control por Gestos", frame)
            cv2.waitKey(1)


def main():
    rclpy.init()
    nodo = NodoGestosMediaPipe()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.detector.close()
        cv2.destroyAllWindows()
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()