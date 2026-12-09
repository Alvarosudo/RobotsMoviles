"""Nombres de topics/servicios y utilidades ROS compartidas por todos los nodos.

Igual que en buscar_rojo: si un nombre de topic está escrito a mano en dos
sitios y uno tiene una errata, ROS no da ningún error, simplemente no llega nada.
"""
import math
import os

from geometry_msgs.msg import PoseStamped

# Re-exportamos la lógica pura para poder hacer "from .comun import ..." en todos los nodos
from .logica import (Inventario, PlanReposicion, buscar_intrusa,  # noqa: F401
                     cargar_mision, frutas_a_texto, frutas_sin_zona,
                     guardar_informe, max_conteo, nueva_incidencia,
                     parsear_conteo, parsear_frutas)

# ---- Interfaz entre nodos ----
TOPIC_FRUTAS = '/detector_frutas/frutas'        # std_msgs/String 'manzana:3,platano:1' ('' = nada)
TOPIC_ANOTADA = '/detector_frutas/anotada'      # sensor_msgs/Image con las cajas de YOLO
SRV_FOTO = '/fotografo/hacer_foto'              # std_srvs/Trigger
ACCION_NAV = '/navigate_to_pose'                # nav2_msgs/action/NavigateToPose

# ---- Valores por defecto ----
TOPIC_CAMARA = '/camera1'                       # mvsim. En el Turtlebot real, p.ej. /camera/color/image_raw
CARPETA_INFORMES = '~/patrulla_frutas'
CARPETA_FOTOS = '~/patrulla_frutas/fotos'
FICHERO_INVENTARIO = '~/patrulla_frutas/inventario.txt'   # se reescribe en tiempo real


def mision_por_defecto() -> str:
    """Ruta al config/mision.yaml instalado con el paquete."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('patrulla_frutas'), 'config', 'mision.yaml')


def crear_pose(x: float, y: float, yaw: float = 0.0, frame: str = 'map') -> PoseStamped:
    """PoseStamped en el plano. yaw en radianes -> cuaternio (0, 0, sin(yaw/2), cos(yaw/2))."""
    pose = PoseStamped()
    pose.header.frame_id = frame
    # stamp = 0 -> "usa la transformada más reciente"
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def pose_de(punto: dict) -> PoseStamped:
    """Punto de la misión ({'x','y','yaw'}) -> PoseStamped."""
    return crear_pose(punto['x'], punto['y'], punto.get('yaw', 0.0))
