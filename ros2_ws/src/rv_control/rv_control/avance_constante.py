"""Nodo de EJEMPLO: publica una velocidad constante en /cmd_vel durante un tiempo y luego detiene el vehículo.

No sigue la pista (no usa la cámara): muestra cómo publicar órdenes al vehículo con parámetros configurables.
Su controlador reemplazará la velocidad fija por una calculada a partir de la percepción.

Uso:  ros2 run rv_control avance_constante --ros-args -p lineal:=0.15 -p angular:=0.0 -p duracion:=4.0
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class AvanceConstante(Node):
    def __init__(self):
        super().__init__("avance_constante")
        self.declare_parameter("topico_cmd_vel", "/cmd_vel")
        self.declare_parameter("lineal", 0.15)      # m/s
        self.declare_parameter("angular", 0.0)      # rad/s (positivo: giro a la izquierda)
        self.declare_parameter("duracion", 3.0)     # s
        self.declare_parameter("frecuencia", 20.0)  # Hz

        self.pub = self.create_publisher(Twist, self.get_parameter("topico_cmd_vel").value, 10)
        self.orden = Twist()
        self.orden.linear.x = float(self.get_parameter("lineal").value)
        self.orden.angular.z = float(self.get_parameter("angular").value)
        self.duracion = float(self.get_parameter("duracion").value)
        self.inicio = None
        self.terminado = False
        self.create_timer(1.0 / float(self.get_parameter("frecuencia").value), self.paso)

    def paso(self):
        if self.pub.get_subscription_count() == 0:      # espera a que el simulador escuche /cmd_vel
            return
        ahora = self.get_clock().now().nanoseconds * 1e-9
        if self.inicio is None:
            self.inicio = ahora
            self.get_logger().info(f"Avanzando: v = {self.orden.linear.x} m/s, ω = {self.orden.angular.z} rad/s "
                                   f"durante {self.duracion} s")
        if ahora - self.inicio < self.duracion:
            self.pub.publish(self.orden)
        else:
            self.pub.publish(Twist())                    # orden de parada
            self.get_logger().info("Detenido")
            self.terminado = True


def main():
    rclpy.init()
    nodo = AvanceConstante()
    try:
        while rclpy.ok() and not nodo.terminado:
            rclpy.spin_once(nodo, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
