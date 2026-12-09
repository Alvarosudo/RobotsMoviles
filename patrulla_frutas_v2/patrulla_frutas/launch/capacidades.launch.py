"""Lanza los nodos "capacidad": detector (YOLO o simulado) y fotógrafo.

  ros2 launch patrulla_frutas capacidades.launch.py                     # YOLO + cámara de mvsim
  ros2 launch patrulla_frutas capacidades.launch.py simulado:=true      # sin YOLO (detector simulado)
  ros2 launch patrulla_frutas capacidades.launch.py topic_imagen:=/camera/color/image_raw   # Turtlebot real
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    simulado = LaunchConfiguration('simulado')
    topic_imagen = LaunchConfiguration('topic_imagen')
    mision = LaunchConfiguration('mision')
    modelo = LaunchConfiguration('modelo')

    return LaunchDescription([
        DeclareLaunchArgument('simulado', default_value='false',
                              description='true: detector_simulado en vez de YOLO'),
        DeclareLaunchArgument('topic_imagen', default_value='/camera1',
                              description='Topic de la cámara RGB'),
        DeclareLaunchArgument('mision', default_value='',
                              description='Fichero de misión (vacío = el del paquete)'),
        DeclareLaunchArgument('modelo', default_value='yolov8n.pt',
                              description='Pesos de YOLO'),

        # --- Percepción: UNO de los dos detectores (misma interfaz) ---
        Node(package='patrulla_frutas', executable='detector_frutas', output='screen',
             condition=UnlessCondition(simulado),
             parameters=[{'topic_imagen': topic_imagen, 'modelo': modelo}]),
        Node(package='patrulla_frutas', executable='detector_simulado', output='screen',
             condition=IfCondition(simulado),
             parameters=[{'mision': mision}]),

        # --- Fotógrafo: con YOLO fotografía la imagen anotada (con las cajas) ---
        Node(package='patrulla_frutas', executable='fotografo', output='screen',
             condition=UnlessCondition(simulado),
             parameters=[{'topic_imagen': '/detector_frutas/anotada'}]),
        Node(package='patrulla_frutas', executable='fotografo', output='screen',
             condition=IfCondition(simulado),
             parameters=[{'topic_imagen': topic_imagen}]),
    ])
