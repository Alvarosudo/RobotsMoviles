import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CamaraPortatilDriver(Node):
    def __init__(self):
        super().__init__("camara_portatil_driver")
        self.declare_parameter("cam_index", -1)  # -1 = buscar cámara válida automáticamente
        self.declare_parameter("topic_salida", "/color/image_raw")

        cam_index = self.get_parameter("cam_index").get_parameter_value().integer_value
        topic_salida = self.get_parameter("topic_salida").get_parameter_value().string_value

        self.cap = self._abrir_camara(cam_index)
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, topic_salida, qos_profile_sensor_data)

        # 15 FPS: fluido para detección y ligero para CPU/Wi-Fi
        self.timer = self.create_timer(1.0 / 15.0, self.publicar_frame)
        self.get_logger().info(f"Publicando webcam en '{topic_salida}' (15 FPS)")

    def _abrir_camara(self, indice_forzado: int) -> cv2.VideoCapture:
        candidatos = [indice_forzado] if indice_forzado >= 0 else [0, 1, 2, 3, 4]
        for idx in candidatos:
            cap = cv2.VideoCapture(idx)
            if cap.isOpened():
                ok, frame = cap.read()
                if ok and frame is not None:
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                    self.get_logger().info(f"Webcam abierta correctamente en /dev/video{idx}")
                    return cap
            cap.release()
        raise RuntimeError(
            "No se encontró ninguna webcam activa en /dev/video0..4. "
            "Revisa la tecla de privacidad de cámara del portátil."
        )

    def publicar_frame(self):
        ok, frame = self.cap.read()
        if not ok:
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "oakd_rgb_camera_optical_frame"
        self.pub.publish(msg)


def main():
    rclpy.init()
    nodo = CamaraPortatilDriver()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.cap.release()
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()