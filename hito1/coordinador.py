import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import String


def normalizar(texto: str) -> str:
    reemplazos = str.maketrans("áéíóúÁÉÍÓÚ", "aeiouAEIOU")
    return texto.strip().lower().translate(reemplazos)


class CoordinadorCestas(BasicNavigator):
    def __init__(self, ruta_json: str):
        super().__init__(node_name="coordinador_cestas")

        with open(ruta_json, "r", encoding="utf-8") as f:
            datos = json.load(f)

        self.initial_pose_cfg = datos["initial_pose"]
        self.cestas = {normalizar(k): v for k, v in datos["cestas"].items()}

        self.cesta_pendiente = None
        self.ocupado = False
        self.inspeccionando = False
        self.detecciones_ventana = []

        self.sub_orden = self.create_subscription(
            String, "/orden_cesta", self.cb_orden, 10
        )
        self.sub_frutas = self.create_subscription(
            String, "/frutas_detectadas", self.cb_frutas, 10
        )
        self.pub_alerta = self.create_publisher(String, "/alerta_cesta", 10)

    def crear_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def cb_orden(self, msg: String):
        objetivo = normalizar(msg.data)
        if objetivo not in self.cestas:
            self.get_logger().warn(
                f"Cesta desconocida '{msg.data}'. Válidas: {list(self.cestas.keys())}"
            )
            return

        if self.ocupado:
            self.get_logger().info(f"Robot ocupado; ignorando nueva orden '{objetivo}'.")
            return

        self.cesta_pendiente = objetivo
        self.get_logger().info(f"Orden recibida: ir a la cesta de '{objetivo}'.")

    def cb_frutas(self, msg: String):
        if not self.inspeccionando or not msg.data.strip():
            return
        frutas = [normalizar(f) for f in msg.data.split(",") if f.strip()]
        self.detecciones_ventana.extend(frutas)

    def inicializar_nav2(self):
        pose_ini = self.crear_pose(
            self.initial_pose_cfg["x"],
            self.initial_pose_cfg["y"],
            self.initial_pose_cfg["yaw"],
        )
        self.setInitialPose(pose_ini)
        self.get_logger().info("Esperando a que Nav2 y AMCL estén activos...")
        self.waitUntilNav2Active()
        self.get_logger().info("Nav2 listo. Esperando órdenes en /orden_cesta...")

    def ir_y_verificar(self, cesta: str):
        self.ocupado = True
        wp = self.cestas[cesta]
        goal_pose = self.crear_pose(wp["x"], wp["y"], wp["yaw"])

        self.get_logger().info(
            f"Navegando a cesta '{cesta}' -> (x={wp['x']}, y={wp['y']}, yaw={wp['yaw']})"
        )
        self.goToPose(goal_pose)

        while not self.isTaskComplete():
            rclpy.spin_once(self, timeout_sec=0.1)

        resultado = self.getResult()
        if resultado != TaskResult.SUCCEEDED:
            self.get_logger().error(f"No se pudo llegar a la cesta '{cesta}' ({resultado}).")
            self.ocupado = False
            return

        self.get_logger().info(
            f"Llegada a cesta '{cesta}'. Inspeccionando frutas durante 3 segundos..."
        )
        self.detecciones_ventana = []
        self.inspeccionando = True

        inicio = time.monotonic()
        while time.monotonic() - inicio < 3.0 and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        self.inspeccionando = False
        self.evaluar_cesta(cesta)
        self.ocupado = False

    def evaluar_cesta(self, cesta_esperada: str):
        alerta = String()
        if not self.detecciones_ventana:
            alerta.data = f"AVISO: No se detectó ninguna fruta en la cesta de {cesta_esperada}."
            self.get_logger().warn(alerta.data)
        else:
            unicas = set(self.detecciones_ventana)
            intrusos = sorted(unicas - {cesta_esperada})
            if intrusos:
                alerta.data = (
                    f"ALERTA: Fruta incorrecta en cesta de {cesta_esperada}. "
                    f"Intrusos detectados: {', '.join(intrusos)}"
                )
                self.get_logger().error(alerta.data)
            else:
                alerta.data = f"OK: La cesta de {cesta_esperada} solo contiene {cesta_esperada}."
                self.get_logger().info(alerta.data)

        self.pub_alerta.publish(alerta)


def main():
    rclpy.init()
    ruta_json = Path(__file__).parent / "waypoints.json"
    nodo = CoordinadorCestas(str(ruta_json))

    try:
        nodo.inicializar_nav2()
        while rclpy.ok():
            rclpy.spin_once(nodo, timeout_sec=0.1)
            if nodo.cesta_pendiente is not None:
                cesta = nodo.cesta_pendiente
                nodo.cesta_pendiente = None
                nodo.ir_y_verificar(cesta)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()