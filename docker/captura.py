#!/usr/bin/env python3
"""Recibe un cuadro de una cámara (por omisión /camera/image_raw), lo guarda como PNG e informa su tamaño y brillo.

Uso (dentro del contenedor): python3 captura.py [salida.png] [segundos_de_espera] [tópico]
Sale con código 0 si recibió un cuadro válido (no vacío y no uniforme) y 1 si no.
"""
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

SALIDA = sys.argv[1] if len(sys.argv) > 1 else "camara_prueba.png"
ESPERA = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
TOPICO = sys.argv[3] if len(sys.argv) > 3 else "/camera/image_raw"


def main():
    rclpy.init()
    nodo = rclpy.create_node("captura_prueba")
    puente = CvBridge()
    recibido = {}

    def al_recibir(msg):
        if "img" not in recibido:
            recibido["img"] = puente.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            recibido["codificacion"] = msg.encoding

    nodo.create_subscription(Image, TOPICO, al_recibir, 10)
    inicio = time.time()
    while "img" not in recibido and time.time() - inicio < ESPERA:
        rclpy.spin_once(nodo, timeout_sec=0.2)
    nodo.destroy_node()
    rclpy.shutdown()

    if "img" not in recibido:
        print(f"ERROR: no llegó ningún cuadro en {ESPERA:.0f} s")
        return 1
    img = recibido["img"]
    cv2.imwrite(SALIDA, img)
    b, g, r = (img[:, :, k].astype(int) for k in range(3))
    rojo = np.count_nonzero((r > 80) & (r > 2 * g) & (r > 2 * b))
    blanco = np.count_nonzero(img.min(axis=2) > 200)
    print(f"Cuadro recibido: {img.shape[1]}×{img.shape[0]} px, codificación {recibido['codificacion']}, "
          f"brillo medio {img.mean():.1f}, desviación {img.std():.1f}; píxeles rojos {rojo}, blancos {blanco}")
    print(f"Guardado en {SALIDA}")
    return 0 if img.std() > 5 else 1


if __name__ == "__main__":
    sys.exit(main())
