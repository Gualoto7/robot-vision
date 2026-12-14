"""Generador de imágenes sintéticas de la pista vistas por la cámara del robot.

Sirve para probar y comparar el pipeline SIN Gazebo, con verdad de terreno
exacta (posición lateral y orientación del robot respecto del eje de la pista).
Usa el mismo modelo de cámara que el nodo de percepción.

Misma pista que el entorno base (rv_gazebo/config/pista.yaml): rectas de 3 m, curvas
de 1 m de radio en el eje, líneas de 2,5 cm con 60 cm entre centros, fondo negro en todo
el plano y cielo gris (0,7) por encima del horizonte. Se recorre en sentido antihorario.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/rv_perception"))
from rv_perception.camera_model import CameraModel  # noqa: E402

L_RECTA = 3.0
R_EJE = 1.0
ANCHO = 0.575          # entre bordes interiores de las líneas
LINEA = 0.025
NEGRO, BLANCO, PISO, PARED = 10, 235, 10, 178   # el piso fuera de la pista también es negro


@dataclass
class Iluminacion:
    nombre: str
    ganancia: float
    desplazamiento: float


ILUMINACIONES = [Iluminacion("baja", 0.35, 0), Iluminacion("normal", 1.0, 0),
                 Iluminacion("alta", 1.45, 55)]


def eje(s: float):
    """Punto (x, y) y rumbo del eje de la pista a la longitud de arco s."""
    per = 2 * L_RECTA + 2 * math.pi * R_EJE
    s = s % per
    h = L_RECTA / 2
    if s < L_RECTA:                                     # recta inferior, +x
        return -h + s, -R_EJE, 0.0
    s -= L_RECTA
    if s < math.pi * R_EJE:                             # curva derecha
        a = -math.pi / 2 + s / R_EJE
        return h + R_EJE * math.cos(a), R_EJE * math.sin(a), a + math.pi / 2
    s -= math.pi * R_EJE
    if s < L_RECTA:                                     # recta superior, -x
        return h - s, R_EJE, math.pi
    s -= L_RECTA
    a = math.pi / 2 + s / R_EJE                         # curva izquierda
    return -h + R_EJE * math.cos(a), R_EJE * math.sin(a), a + math.pi / 2


def es_curva(s: float) -> bool:
    per = 2 * L_RECTA + 2 * math.pi * R_EJE
    s = s % per
    return (L_RECTA <= s < L_RECTA + math.pi * R_EJE) or s >= 2 * L_RECTA + math.pi * R_EJE


def lateral_mundo(xw, yw):
    """Desplazamiento lateral respecto del eje (+ hacia el interior = izquierda)."""
    h = L_RECTA / 2
    cx = np.clip(xw, -h, h)
    r = np.hypot(xw - cx, yw)
    return R_EJE - r


def pose_robot(s: float, offset: float, dpsi: float):
    x, y, rumbo = eje(s)
    nx, ny = -math.sin(rumbo), math.cos(rumbo)          # normal izquierda
    return x + offset * nx, y + offset * ny, rumbo + dpsi


def renderizar(cam: CameraModel, pose, obstaculo=None, ilum: Iluminacion = ILUMINACIONES[1],
               ruido: float = 0.0, sombra: bool = False, rng=None, sobre=2) -> np.ndarray:
    """Devuelve una imagen BGR (alto_px x ancho_px).

    obstaculo: (xw, yw, lado) centro de una caja cúbica roja de lado `lado`.
    """
    rng = rng or np.random.default_rng(0)
    W, H = cam.ancho_px * sobre, cam.alto_px * sobre
    cam2 = CameraModel(W, H, cam.hfov_deg, cam.altura_m, cam.inclinacion_deg, cam.adelanto_m)
    uu, vv = np.meshgrid(np.arange(W) + 0.5, np.arange(H) + 0.5)
    X, Y = cam2.pixel_a_suelo(uu, vv)
    xr, yr, th = pose
    c, s = math.cos(th), math.sin(th)
    xw = xr + c * X - s * Y
    yw = yr + s * X + c * Y
    lat = np.abs(lateral_mundo(xw, yw))
    img = np.full((H, W), PARED, np.float32)
    suelo = np.isfinite(X)
    img[suelo] = PISO
    dentro = suelo & (lat < ANCHO / 2 + LINEA)
    img[dentro] = NEGRO
    linea = suelo & (lat >= ANCHO / 2) & (lat < ANCHO / 2 + LINEA)
    img[linea] = BLANCO
    bgr = np.repeat(img[:, :, None], 3, axis=2)

    if obstaculo is not None:
        _dibujar_caja(bgr, cam2, pose, obstaculo)

    bgr = cv2.resize(bgr, (cam.ancho_px, cam.alto_px), interpolation=cv2.INTER_AREA)
    bgr = bgr * ilum.ganancia + ilum.desplazamiento
    if sombra:
        rampa = np.linspace(0.45, 1.0, cam.ancho_px, dtype=np.float32)[None, :, None]
        bgr = bgr * rampa
    if ruido > 0:
        bgr = bgr + rng.normal(0, ruido, bgr.shape).astype(np.float32)
    return np.clip(bgr, 0, 255).astype(np.uint8)


def _dibujar_caja(bgr, cam, pose, obst):
    xo, yo, lado = obst
    xr, yr, th = pose
    c, s = math.cos(th), math.sin(th)
    d = lado / 2
    esquinas = []
    for dz in (0, lado):
        for dx, dy in ((-d, -d), (d, -d), (d, d), (-d, d)):
            wx, wy = xo + dx, yo + dy
            X = c * (wx - xr) + s * (wy - yr)
            Y = -s * (wx - xr) + c * (wy - yr)
            esquinas.append((X, Y, dz))
    E = np.array(esquinas)
    caras = {"sup": [4, 5, 6, 7], "a": [0, 1, 5, 4], "b": [1, 2, 6, 5],
             "c": [2, 3, 7, 6], "d": [3, 0, 4, 7]}
    color = {"sup": (40, 40, 235), "a": (25, 25, 190), "b": (20, 20, 165),
             "c": (25, 25, 190), "d": (20, 20, 165)}
    orden = sorted(caras, key=lambda k: -np.linalg.norm(E[caras[k], :2].mean(0)))
    for k in orden:
        P = E[caras[k]]
        if (P[:, 0] <= cam.adelanto_m + 0.01).any():
            continue
        u, v = cam.suelo_a_pixel(P[:, 0], P[:, 1], P[:, 2])
        if not (np.isfinite(u).all() and np.isfinite(v).all()):
            continue
        poly = np.stack([u, v], 1).astype(np.int32)
        cv2.fillConvexPoly(bgr, poly, color[k], lineType=cv2.LINE_AA)


def obstaculo_en_robot(pose, obst):
    """Posición (X, Y) del borde más cercano de la caja en el marco del robot."""
    xo, yo, lado = obst
    xr, yr, th = pose
    c, s = math.cos(th), math.sin(th)
    X = c * (xo - xr) + s * (yo - yr)
    Y = -s * (xo - xr) + c * (yo - yr)
    return X - lado / 2, Y


def centro_en_robot(pose, x_m: float) -> float:
    """Verdad de terreno: posición lateral Y (marco del robot) del eje de la pista
    a la distancia x_m por delante del robot (raíz más cercana a Y = 0)."""
    xr, yr, th = pose
    c, s = math.cos(th), math.sin(th)
    Y = np.linspace(-0.9, 0.9, 3601)
    xw = xr + c * x_m - s * Y
    yw = yr + s * x_m + c * Y
    f = lateral_mundo(xw, yw)
    cruces = np.where(np.sign(f[:-1]) != np.sign(f[1:]))[0]
    if len(cruces) == 0:
        return float("nan")
    i = cruces[np.argmin(np.abs(Y[cruces]))]
    return float(Y[i] - f[i] * (Y[i + 1] - Y[i]) / (f[i + 1] - f[i]))


def s_de_punto(xw: float, yw: float) -> float:
    """Longitud de arco del punto del eje más cercano (sentido antihorario)."""
    h = L_RECTA / 2
    if -h <= xw <= h:
        return (xw + h) if yw < 0 else L_RECTA + math.pi * R_EJE + (h - xw)
    if xw > h:
        a = math.atan2(yw, xw - h)                       # -pi/2 .. pi/2
        return L_RECTA + (a + math.pi / 2) * R_EJE
    a = math.atan2(yw, xw + h) % (2 * math.pi)            # pi/2 .. 3pi/2
    return 2 * L_RECTA + math.pi * R_EJE + (a - math.pi / 2) * R_EJE
