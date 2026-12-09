"""Fija la pose inicial de AMCL por código (equivale a '2D Pose Estimate' en rviz2).

ros2 run patrulla_frutas pose_inicial --ros-args -p x:=-10.0 -p y:=10.0 -p yaw:=-90.0
"""
import math

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator

from .comun import crear_pose


def main():
    rclpy.init()
    nav = BasicNavigator()
    nav.declare_parameter('x', -10.0)
    nav.declare_parameter('y', 10.0)
    nav.declare_parameter('yaw', -90.0)          # grados
    x, y, yaw = (nav.get_parameter(n).value for n in ('x', 'y', 'yaw'))

    pose = crear_pose(x, y, math.radians(yaw))
    pose.header.stamp = nav.get_clock().now().to_msg()
    nav.setInitialPose(pose)
    nav.get_logger().info(f'Pose inicial: ({x}, {y}, {yaw}º). Esperando a que Nav2 esté activo...')
    nav.waitUntilNav2Active()
    nav.get_logger().info('Nav2 activo')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
