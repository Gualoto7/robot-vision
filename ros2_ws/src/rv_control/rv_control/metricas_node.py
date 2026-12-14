"""Nodo ROS2 de registro de métricas (RNF-08).

Usa /verdad/odometria SOLO PARA MEDIR (nunca para navegar): ningún otro nodo
se suscribe a ese tópico. Escribe un CSV por corrida con el formato que lee
herramientas/analizar_corridas.py.

Parámetros: archivo (ruta del CSV), escenario (etiqueta).
"""
from __future__ import annotations

import csv
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

from rv_perception import interfaz as I

COLUMNAS = ["t", "x", "y", "yaw", "estado", "valida", "y_centro", "offset_est",
            "obs_det", "obs_dist", "t_proc_ms", "v", "w"]


class NodoMetricas(Node):
    def __init__(self):
        super().__init__("metricas")
        self.declare_parameter("escenario", "E1")
        self.declare_parameter("archivo", "")
        archivo = self.get_parameter("archivo").value
        if not archivo:
            # en el entorno base la raíz del repositorio es /rv; si no, la carpeta actual
            carpeta = "/rv/resultados/gazebo" if os.path.isdir("/rv") else "resultados/gazebo"
            os.makedirs(carpeta, exist_ok=True)
            archivo = f"{carpeta}/{self.get_parameter('escenario').value}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        self.f = open(archivo, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(COLUMNAS)
        self.pose = None
        self.estado = "SEGUIR"
        self.cmd = (0.0, 0.0)
        self.t0 = None
        self.create_subscription(Odometry, "/verdad/odometria", self.cb_verdad, 10)
        self.create_subscription(String, "/rv/estado", self.cb_estado, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cb_cmd, 10)
        self.create_subscription(Float32MultiArray, "/rv/percepcion", self.cb_percepcion, 10)
        self.get_logger().info(f"Registrando métricas en {archivo}")

    def cb_verdad(self, m: Odometry) -> None:
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def cb_estado(self, m: String) -> None:
        self.estado = m.data

    def cb_cmd(self, m: Twist) -> None:
        self.cmd = (m.linear.x, m.angular.z)

    def cb_percepcion(self, m: Float32MultiArray) -> None:
        if self.pose is None:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = t
        d = m.data
        self.w.writerow([f"{t - self.t0:.4f}", f"{self.pose[0]:.4f}", f"{self.pose[1]:.4f}",
                         f"{self.pose[2]:.4f}", self.estado, int(d[I.P_VALIDA] > 0.5),
                         f"{d[I.P_Y_CENTRO]:.4f}", f"{d[I.P_OFFSET]:.4f}", int(d[I.P_OBS_DET] > 0.5),
                         f"{d[I.P_OBS_DIST]:.4f}", f"{d[I.P_T_PROC_MS]:.3f}",
                         f"{self.cmd[0]:.4f}", f"{self.cmd[1]:.4f}"])

    def destroy_node(self):
        self.f.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoMetricas()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
