"""Simulación cinemática de lazo cerrado SIN Gazebo.

Encadena exactamente los mismos módulos que los nodos ROS2:
  render de la cámara -> DetectorObstaculo + DetectorPista -> FSMRebase -> PIDDireccion
  -> modelo uniciclo (con retardo de un cuadro y respuesta de primer orden)
y registra un CSV con el MISMO formato que el nodo `metricas` en Gazebo, de modo
que `analizar_corridas.py` sirve para ambos.

Es una verificación de la lógica (percepción, decisión y control) antes de
Gazebo. NO sustituye la validación en Gazebo: la cinemática es ideal.

Uso: python3 herramientas/sim_lazo_cerrado.py --escenarios todos --repeticiones 3
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "herramientas"))
sys.path.insert(0, str(RAIZ / "ros2_ws/src/rv_perception"))
sys.path.insert(0, str(RAIZ / "ros2_ws/src/rv_control"))

from sintetico import ILUMINACIONES, L_RECTA, R_EJE, eje, pose_robot, renderizar  # noqa: E402
from rv_perception.camera_model import CameraModel  # noqa: E402
from rv_perception.lane_detector import DetectorPista  # noqa: E402
from rv_perception.obstacle_detector import DetectorObstaculo  # noqa: E402
from rv_control.fsm_rebase import EntradaFSM, FSMRebase  # noqa: E402
from rv_control.pid import PIDDireccion  # noqa: E402

FPS_CAMARA = 30.0
PERIMETRO = 2 * L_RECTA + 2 * math.pi * R_EJE
COLUMNAS = ["t", "x", "y", "yaw", "estado", "valida", "y_centro", "offset_est",
            "obs_det", "obs_dist", "t_proc_ms", "v", "w"]

ESCENARIOS = {
    # nombre: (iluminación, ruido, sombra, obstáculo (s, lateral) o None)
    "E1_normal_sin_obst": ("normal", 0.0, False, None),
    # s = 2.3 m es el obstáculo del mundo de Gazebo, en (0,8; −1,0)
    "E2_normal_obst_recta": ("normal", 0.0, False, (2.3, 0.0)),
    "E3_normal_obst_lateral": ("normal", 0.0, False, (2.3, 0.08)),
    "E4_baja_ruido_obst": ("baja", 10.0, True, (2.3, 0.0)),
    "E5_alta_obst": ("alta", 0.0, False, (2.3, -0.08)),
    "E6_normal_ruido25_obst": ("normal", 25.0, False, (2.3, 0.0)),
}


def correr(nombre, ilum, ruido, sombra, obst_s, semilla, salida: Path, video=None, cuadro_cb=None):
    rng = np.random.default_rng(semilla)
    cam = CameraModel()
    dp = DetectorPista(cam)
    do = DetectorObstaculo(cam)
    fsm = FSMRebase()
    pid = PIDDireccion()
    il = next(i for i in ILUMINACIONES if i.nombre == ilum)
    obst = None
    if obst_s is not None:
        s_o, lat = obst_s
        xo, yo, rumbo = eje(s_o)
        obst = (xo - lat * math.sin(rumbo), yo + lat * math.cos(rumbo), 0.10)
    # arranque del mundo de Gazebo: (−1,2; −1,0) mirando a +x  ->  s = 0,3 m
    x, y, th = pose_robot(0.3, rng.uniform(-0.05, 0.05), rng.uniform(-0.1, 0.1))
    v = w = 0.0
    cmd = (0.0, 0.0)
    dt = 1.0 / FPS_CAMARA
    tau = 0.10                                  # respuesta de primer orden de los motores
    recorrido, t = 0.0, 0.0
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
    filas = []
    while recorrido < PERIMETRO and t < 150:
        img = renderizar(cam, (x, y, th), obst, il, ruido, sombra, rng, sobre=1)
        t0 = time.perf_counter()
        ro = do.procesar(img)
        excl = cv2.dilate(do.mascara, kernel)
        rp = dp.procesar(img, excl)
        pol = (rp.a, rp.b, rp.c)
        ent = EntradaFSM(rp.valida, rp.y_centro_m, rp.offset_robot_m,
                         lambda xx, p_=pol: p_[0] + p_[1] * xx + p_[2] * xx * xx,
                         ro.detectado, ro.distancia_m, ro.lateral_m)
        sal = fsm.actualizar(dt, ent, v)
        if sal.estado == "PERDIDA":
            nuevo = (sal.v_ref, sal.w_busqueda)
        elif rp.valida:
            nuevo = pid.calcular(rp.y_centro_m + sal.p_ref, dt, sal.v_ref)
        else:
            nuevo = cmd                           # mantiene el último comando
        t_proc = (time.perf_counter() - t0) * 1000
        filas.append([t, x, y, th, sal.estado, int(rp.valida), rp.y_centro_m, rp.offset_robot_m,
                      int(ro.detectado), ro.distancia_m, t_proc, cmd[0], cmd[1]])
        if cuadro_cb is not None:
            cuadro_cb(img, rp, ro, sal.estado, (x, y, th), obst, cam)
        if video is not None:
            video.write(cv2.resize(_anotar(img, rp, ro, sal.estado, cam), (640, 480)))
        # aplica el comando del cuadro anterior (latencia de un cuadro)
        a = dt / (tau + dt)
        v += a * (cmd[0] - v)
        w += a * (cmd[1] - w)
        cmd = nuevo
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        recorrido += abs(v) * dt
        t += dt
    ruta = salida / f"{nombre}_r{semilla}.csv"
    if obst is not None:   # posición real del obstáculo para el analizador (solo medición)
        ruta.with_suffix(".json").write_text(json.dumps({"obstaculo": {"x": obst[0], "y": obst[1],
                                                                       "lado_m": obst[2]}}))
    with open(ruta, "w", newline="") as f:
        wr = csv.writer(f)
        wr.writerow(COLUMNAS)
        wr.writerows(filas)
    return ruta, fsm.rebases_completados


def _anotar(img, rp, ro, estado, cam):
    vis = img.copy()
    for u, v, *_ in rp.puntos:
        cv2.circle(vis, (int(u), int(v)), 2, (0, 255, 0), -1)
    if rp.valida:
        for xx in np.linspace(0.25, 0.85, 16):
            yy = rp.a + rp.b * xx + rp.c * xx * xx
            u, v = cam.suelo_a_pixel(xx, yy)
            if np.isfinite(u):
                cv2.circle(vis, (int(u), int(v)), 2, (0, 255, 255), -1)
    if ro.detectado:
        x_, y_, w_, h_ = ro.bbox
        cv2.rectangle(vis, (x_, y_), (x_ + w_, y_ + h_), (255, 0, 255), 1)
    cv2.putText(vis, estado, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    return vis


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--escenarios", default="todos")
    ap.add_argument("--repeticiones", type=int, default=3)
    ap.add_argument("--video", action="store_true", help="graba un MP4 de la primera repetición")
    a = ap.parse_args()
    nombres = list(ESCENARIOS) if a.escenarios == "todos" else a.escenarios.split(",")
    salida = RAIZ / "resultados/lazo_cerrado"
    salida.mkdir(parents=True, exist_ok=True)
    for n in nombres:
        il, ru, so, ob = ESCENARIOS[n]
        for r in range(a.repeticiones):
            vid = None
            if a.video and r == 0:
                vid = cv2.VideoWriter(str(salida / f"{n}.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                      FPS_CAMARA, (640, 480))
            ruta, nreb = correr(n, il, ru, so, ob, r + 1, salida, vid)
            if vid is not None:
                vid.release()
            print(f"{n} rep {r + 1}: {ruta.name} rebases={nreb}", flush=True)


if __name__ == "__main__":
    main()
