"""Muestra EN VIVO, en una ventana, la simulación de lazo cerrado (sin Gazebo).

Funciona en cualquier PC (Windows, Linux o Mac) con Python 3.10+:
    pip install opencv-python numpy pillow pyyaml
    python herramientas/ver_en_vivo.py                     # escenario E2
    python herramientas/ver_en_vivo.py E4_baja_ruido_obst  # otro escenario
Escenarios: E1_normal_sin_obst, E2_normal_obst_recta, E3_normal_obst_lateral,
            E4_baja_ruido_obst, E5_alta_obst, E6_normal_ruido25_obst
Teclas: q o Esc para salir.
"""
from __future__ import annotations

import sys
from pathlib import Path

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parent))
import video_demo  # noqa: E402
from sim_lazo_cerrado import ESCENARIOS  # noqa: E402


class Ventana:
    """Reemplaza al grabador de video: muestra cada cuadro en pantalla."""

    def write(self, img):
        cv2.imshow("Robot-Vision (simulacion propia)", img)
        if cv2.waitKey(16) & 0xFF in (ord("q"), 27):
            cv2.destroyAllWindows()
            raise SystemExit(0)


def main():
    nombre = sys.argv[1] if len(sys.argv) > 1 else "E2_normal_obst_recta"
    if nombre not in ESCENARIOS:
        print("Escenarios disponibles:", ", ".join(ESCENARIOS))
        return
    video_demo.ACELERACION = 1
    video_demo.escena(nombre, nombre.replace("_", " "), Ventana())
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
