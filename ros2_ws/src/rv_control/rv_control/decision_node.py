"""Nodo ROS2 de decisión: máquina de estados de navegación y rebase.

Suscribe:  /rv/percepcion (Float32MultiArray), /cmd_vel (Twist, para estimar el avance
           durante PASAR a partir del comando, no de un sensor)
Publica:   /rv/referencia (Float32MultiArray: p_ref, v_ref, estado, w_busqueda)
           /rv/estado (std_msgs/String)
"""
from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, String

from rv_perception import interfaz as I

from .fsm_rebase import EntradaFSM, FSMRebase, ParamsFSM


class NodoDecision(Node):
    def __init__(self):
        super().__init__("decision")
        vals = {}
        for nombre, campo in ParamsFSM.__dataclass_fields__.items():
            self.declare_parameter(f"fsm.{nombre}", campo.default)
            vals[nombre] = self.get_parameter(f"fsm.{nombre}").value
        self.fsm = FSMRebase(ParamsFSM(**vals))
        self.v_cmd = 0.0
        self._t_prev = None
        self.create_subscription(Float32MultiArray, "/rv/percepcion", self.cb_percepcion, 10)
        self.create_subscription(Twist, "/cmd_vel", self.cb_cmd, 10)
        self.pub_ref = self.create_publisher(Float32MultiArray, "/rv/referencia", 10)
        self.pub_estado = self.create_publisher(String, "/rv/estado", 10)
        self.get_logger().info("Decisión lista (FSM: SEGUIR/EVADIR/PASAR/RETORNAR/PERDIDA)")

    def cb_cmd(self, msg: Twist) -> None:
        self.v_cmd = msg.linear.x

    def cb_percepcion(self, msg: Float32MultiArray) -> None:
        d = msg.data
        ahora = self.get_clock().now().nanoseconds * 1e-9
        dt = 1.0 / 30.0 if self._t_prev is None else min(0.2, max(1e-3, ahora - self._t_prev))
        self._t_prev = ahora
        e = EntradaFSM(valida=d[I.P_VALIDA] > 0.5, y_centro=d[I.P_Y_CENTRO], offset=d[I.P_OFFSET],
                       eje_en=lambda x, dd=list(d): I.eval_eje(dd, x),
                       obs_det=d[I.P_OBS_DET] > 0.5, obs_dist=d[I.P_OBS_DIST], obs_lat=d[I.P_OBS_LAT])
        estado_previo = self.fsm.estado
        s = self.fsm.actualizar(dt, e, self.v_cmd)
        if s.estado != estado_previo:
            self.get_logger().info(f"{estado_previo} -> {s.estado} (p_ref objetivo {self.fsm.p_obj:+.2f} m)")
        ref = [0.0] * I.R_LARGO
        ref[I.R_P_REF], ref[I.R_V_REF] = s.p_ref, s.v_ref
        ref[I.R_ESTADO] = float(I.ESTADOS.index(s.estado))
        ref[I.R_W_BUSQUEDA] = s.w_busqueda
        self.pub_ref.publish(Float32MultiArray(data=ref))
        self.pub_estado.publish(String(data=s.estado))


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoDecision()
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
