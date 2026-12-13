"""Nodo ROS2 de percepción.

Suscribe:  /camera/image_raw (sensor_msgs/Image)  -- única fuente de información del entorno
Publica:   /rv/percepcion (std_msgs/Float32MultiArray, ver interfaz.py)
           /rv/imagen_depuracion (sensor_msgs/Image, anotada) si publicar_depuracion=true
Parámetros: config/percepcion.yaml (cámara, pista, obstáculo y pruebas de robustez)
"""
from __future__ import annotations

import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray

from . import interfaz as I
from .camera_model import CameraModel
from .lane_detector import DetectorPista, ParamsPista
from .obstacle_detector import DetectorObstaculo, ParamsObstaculo


def _declarar(nodo: Node, prefijo: str, dataclass_cls) -> dict:
    """Declara un parámetro ROS por cada campo del dataclass y devuelve sus valores."""
    vals = {}
    for nombre, campo in dataclass_cls.__dataclass_fields__.items():
        clave = f"{prefijo}.{nombre}"
        nodo.declare_parameter(clave, campo.default)
        vals[nombre] = nodo.get_parameter(clave).value
    return vals


class NodoPercepcion(Node):
    def __init__(self):
        super().__init__("percepcion")
        self.declare_parameter("topico_imagen", "/camera/image_raw")
        self.declare_parameter("publicar_depuracion", True)
        self.declare_parameter("prueba.ruido_sigma", 0.0)      # ruido gaussiano añadido (pruebas)
        self.declare_parameter("prueba.ganancia", 1.0)         # escala de brillo (pruebas)
        self.declare_parameter("dilatacion_obstaculo_px", 7)

        cam = CameraModel(**_declarar(self, "camara", CameraModel))
        self.cam = cam
        self.det_pista = DetectorPista(cam, ParamsPista(**_declarar(self, "pista", ParamsPista)))
        self.det_obs = DetectorObstaculo(cam, ParamsObstaculo(**_declarar(self, "obstaculo",
                                                                          ParamsObstaculo)))
        k = int(self.get_parameter("dilatacion_obstaculo_px").value)
        self._k_dil = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
        self.bridge = CvBridge()
        self.rng = np.random.default_rng(0)

        topico = self.get_parameter("topico_imagen").value
        self.sub = self.create_subscription(Image, topico, self.cb_imagen, qos_profile_sensor_data)
        self.pub = self.create_publisher(Float32MultiArray, "/rv/percepcion", 10)
        self.pub_dbg = self.create_publisher(Image, "/rv/imagen_depuracion", 2)
        self._n, self._t_ref, self._t_acum = 0, time.monotonic(), 0.0
        h = cam.huella()
        self.get_logger().info(
            f"Percepción lista ({cam.ancho_px}x{cam.alto_px}, método={self.det_pista.p.metodo}); "
            f"suelo visible desde {h['x_min_m']:.2f} m; suscrito a {topico}")

    # ------------------------------------------------------------------ #
    def cb_imagen(self, msg: Image) -> None:
        t0 = time.perf_counter()
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        if bgr.shape[1] != self.cam.ancho_px or bgr.shape[0] != self.cam.alto_px:
            bgr = cv2.resize(bgr, (self.cam.ancho_px, self.cam.alto_px), interpolation=cv2.INTER_AREA)
        bgr = self._perturbar(bgr)

        ro = self.det_obs.procesar(bgr)
        excluir = cv2.dilate(self.det_obs.mascara, self._k_dil)
        rp = self.det_pista.procesar(bgr, excluir)
        t_ms = (time.perf_counter() - t0) * 1000.0

        d = [0.0] * I.P_LARGO
        d[I.P_VALIDA] = float(rp.valida)
        d[I.P_Y_CENTRO] = rp.y_centro_m
        d[I.P_OFFSET] = rp.offset_robot_m
        d[I.P_ANGULO] = rp.angulo_rad
        d[I.P_POL_A], d[I.P_POL_B], d[I.P_POL_C] = rp.a, rp.b, rp.c
        d[I.P_N_LINEAS] = float(rp.n_lineas)
        d[I.P_OBS_DET] = float(ro.detectado)
        d[I.P_OBS_DIST] = ro.distancia_m if ro.detectado else -1.0
        d[I.P_OBS_LAT] = ro.lateral_m if ro.detectado else 0.0
        d[I.P_OBS_AREA] = float(ro.area_px)
        d[I.P_T_PROC_MS] = t_ms
        self.pub.publish(Float32MultiArray(data=[float(x) for x in d]))

        if self.get_parameter("publicar_depuracion").value and self.pub_dbg.get_subscription_count():
            self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(self._anotar(bgr, rp, ro), "bgr8"))
        self._registrar_fps(t_ms)

    def _perturbar(self, bgr):
        g = float(self.get_parameter("prueba.ganancia").value)
        s = float(self.get_parameter("prueba.ruido_sigma").value)
        if g == 1.0 and s <= 0.0:
            return bgr
        img = bgr.astype(np.float32) * g
        if s > 0:
            img += self.rng.normal(0, s, img.shape).astype(np.float32)
        return np.clip(img, 0, 255).astype(np.uint8)

    def _anotar(self, bgr, rp, ro):
        vis = bgr.copy()
        cv2.line(vis, (0, self.det_pista.v_sup), (vis.shape[1], self.det_pista.v_sup), (80, 80, 80), 1)
        for u, v, _x, _y, k in rp.puntos:
            cv2.circle(vis, (int(u), int(v)), 2, (0, 255, 0) if k == "L" else (255, 128, 0), -1)
        if rp.valida:
            for x in np.linspace(0.25, self.det_pista.p.x_lejos_m, 16):
                u, v = self.cam.suelo_a_pixel(x, rp.a + rp.b * x + rp.c * x * x)
                if np.isfinite(u):
                    cv2.circle(vis, (int(u), int(v)), 2, (0, 255, 255), -1)
        if ro.detectado:
            x, y, w, h = ro.bbox
            cv2.rectangle(vis, (x, y), (x + w, y + h), (255, 0, 255), 1)
            cv2.putText(vis, f"{ro.distancia_m:.2f} m", (x, max(10, y - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 0, 255), 1)
        return vis

    def _registrar_fps(self, t_ms):
        self._n += 1
        self._t_acum += t_ms
        ahora = time.monotonic()
        if ahora - self._t_ref >= 5.0:
            fps = self._n / (ahora - self._t_ref)
            self.get_logger().info(f"{fps:.1f} cuadros/s, procesamiento medio {self._t_acum / self._n:.2f} ms")
            self._n, self._t_ref, self._t_acum = 0, ahora, 0.0


def main(args=None):
    rclpy.init(args=args)
    nodo = NodoPercepcion()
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
