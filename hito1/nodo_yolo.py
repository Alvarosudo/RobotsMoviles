from pathlib import Path
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ultralytics import YOLO

# Normaliza posibles etiquetas del dataset al formato esperado por el coordinador
NORMALIZAR_FRUTA = {
    "platano": "platano",
    "plátano": "platano",
    "banana": "platano",
    "manzana": "manzana",
    "apple": "manzana",
    "naranja": "naranja",
    "orange": "naranja",
}


class NodoYoloFrutas(Node):
    def __init__(self):
        super().__init__("nodo_yolo_frutas")
        ruta_por_defecto = str(Path(__file__).resolve().parent / "best.pt")

        self.declare_parameter("model_path", ruta_por_defecto)
        self.declare_parameter("image_topic", "/color/image_raw")
        self.declare_parameter("conf", 0.45)
        self.declare_parameter("mostrar_video", True)

        model_path = self.get_parameter("model_path").get_parameter_value().string_value
        image_topic = self.get_parameter("image_topic").get_parameter_value().string_value
        self.conf = self.get_parameter("conf").get_parameter_value().double_value
        self.mostrar_video = self.get_parameter("mostrar_video").get_parameter_value().bool_value

        # Si pasan un nombre relativo (ej. "best.pt"), lo busca junto a este script
        ruta_modelo = Path(model_path)
        if not ruta_modelo.is_absolute():
            ruta_modelo = Path(__file__).resolve().parent / ruta_modelo

        self.bridge = CvBridge()
        self.model = YOLO(str(ruta_modelo))
        self.ultima_publicacion = ""

        self.sub_img = self.create_subscription(
            Image, image_topic, self.cb_imagen, qos_profile_sensor_data
        )
        self.pub_frutas = self.create_publisher(String, "/frutas_detectadas", 10)
        self.get_logger().info(
            f"YOLO listo con '{ruta_modelo.name}' | Clases: {self.model.names} | "
            f"Topic: '{image_topic}' (conf={self.conf})"
        )

    def cb_imagen(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        resultados = self.model.predict(
            frame,
            conf=self.conf,
            verbose=False,
        )

        detectadas = set()
        for r in resultados:
            for caja in r.boxes:
                clase_id = int(caja.cls[0])
                nombre_raw = str(self.model.names.get(clase_id, "")).strip().lower()
                if nombre_raw:
                    fruta = NORMALIZAR_FRUTA.get(nombre_raw, nombre_raw)
                    detectadas.add(fruta)

        if detectadas:
            salida = ",".join(sorted(detectadas))
            out_msg = String()
            out_msg.data = salida
            self.pub_frutas.publish(out_msg)

            if salida != self.ultima_publicacion:
                self.get_logger().info(f"Frutas detectadas: {salida}")
                self.ultima_publicacion = salida
        else:
            self.ultima_publicacion = ""

        if self.mostrar_video:
            anotado = resultados[0].plot()
            cv2.imshow("YOLO - Deteccion de Frutas", anotado)
            cv2.waitKey(1)


def main():
    rclpy.init()
    nodo = NodoYoloFrutas()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()