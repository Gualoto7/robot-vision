"""Nodo ROS2 de control: PID de dirección -> /cmd_vel.

Suscribe:  /rv/percepcion, /rv/referencia (Float32MultiArray)
Publica:   /cmd_vel (geometry_msgs/Twist)
Seguridad: si no llegan percepciones en `timeout_s`, detiene el vehículo.
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from rv_perception import interfaz as I

from .pid import ParamsPID, PIDDireccion


class NodoControl(Node):
    def __init__(self):
        super().__init__("control")
        vals = {}
        for nombre, campo in ParamsPID.__dataclass_fields__.items():
            self.declare_parameter(f"pid.{nombre}", campo.default)
            vals[nombre] = self.get_parameter(f"pid.{nombre}").value
        self.declare_parameter("timeout_s", 0.5)
        self.declare_parameter("habilitado", True)
        self.pid = PIDDireccion(ParamsPID(**vals))
        self.ref = None
        self.ultimo = (0.0, 0.0)
        self._t_prev = None
        self._t_ult_perc = self.get_clock().now()
        self.create_subscription(Float32MultiArray, "/rv/percepcion", self.cb_percepcion, 10)
        self.create_subscription(Float32MultiArray, "/rv/referencia", self.cb_referencia, 10)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_timer(0.1, self.vigilar)
        self.get_logger().info("Control listo (PID de dirección)")

    def cb_referencia(self, msg: Float32MultiArray) -> None:
        self.ref = list(msg.data)

    def cb_percepcion(self, msg: Float32MultiArray) -> None:
        self._t_ult_perc = self.get_clock().now()
        if self.ref is None or not self.get_parameter("habilitado").value:
            return
        ahora = self._t_ult_perc.nanoseconds * 1e-9
        dt = 1.0 / 30.0 if self._t_prev is None else min(0.2, max(1e-3, ahora - self._t_prev))
        self._t_prev = ahora
        d = msg.data
        estado = I.ESTADOS[int(self.ref[I.R_ESTADO])]
        if estado == "PERDIDA":
            v, w = self.ref[I.R_V_REF], self.ref[I.R_W_BUSQUEDA]
            self.pid.reiniciar()
        elif d[I.P_VALIDA] > 0.5:
            e = d[I.P_Y_CENTRO] + self.ref[I.R_P_REF]
            v, w = self.pid.calcular(e, dt, self.ref[I.R_V_REF])
        else:
            v, w = self.ultimo              # pérdida momentánea: mantiene el último comando
        self.ultimo = (v, w)
        self._publicar(v, w)

    def vigilar(self) -> None:
        if (self.get_clock().now() - self._t_ult_perc).nanoseconds * 1e-9 > self.get_parameter("timeout_s").value:
            self._publicar(0.0, 0.0)

    def _publicar(self, v: float, w: float) -> None:
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        self.pub.publish(t)


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoControl()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo._publicar(0.0, 0.0)
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
