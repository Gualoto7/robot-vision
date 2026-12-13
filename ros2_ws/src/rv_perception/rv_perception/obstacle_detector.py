"""Detección visual del obstáculo estático (caja roja de 10 cm).

Métodos comparados en la sección 6 (todos de la Unidad 2):
  - 'hsv'        umbral de color en HSV (dos rangos de tono para el rojo)  (seleccionado)
  - 'ratio_rgb'  dominancia del canal rojo: R > k·G y R > k·B
  - 'gris'       banda de intensidad en escala de grises (referencia, sin color)
Antes: suavizado gaussiano. Después: morfología (apertura + cierre), contornos y filtro por área. El punto
inferior central del contorno se proyecta al suelo para estimar la distancia.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np

from .camera_model import CameraModel

METODOS = ("hsv", "ratio_rgb", "gris")


@dataclass
class ParamsObstaculo:
    metodo: str = "hsv"
    h_bajo_1: int = 0
    h_alto_1: int = 10
    h_bajo_2: int = 170
    h_alto_2: int = 180
    s_min: int = 100
    v_min: int = 20
    ratio_k: float = 1.6
    r_min: int = 30
    gris_bajo: int = 50
    gris_alto: int = 110
    area_min_px: int = 40
    blur_k: int = 5                # suavizado gaussiano previo (reduce el ruido de color)
    apertura_k: int = 3
    cierre_k: int = 5

    @classmethod
    def desde_parametros(cls, p: dict) -> "ParamsObstaculo":
        return cls(**{k: p[k] for k in cls.__dataclass_fields__ if k in p})


@dataclass
class ResultadoObstaculo:
    detectado: bool = False
    distancia_m: float = float("nan")   # X en el suelo del borde inferior
    lateral_m: float = float("nan")     # Y en el suelo (+ izquierda)
    area_px: int = 0
    bbox: tuple = field(default_factory=tuple)  # (x, y, w, h)


class DetectorObstaculo:
    def __init__(self, cam: CameraModel, p: ParamsObstaculo | None = None):
        self.cam = cam
        self.p = p or ParamsObstaculo()
        if self.p.metodo not in METODOS:
            raise ValueError(f"metodo debe ser uno de {METODOS}")
        self._ko = cv2.getStructuringElement(cv2.MORPH_RECT, (self.p.apertura_k,) * 2)
        self._kc = cv2.getStructuringElement(cv2.MORPH_RECT, (self.p.cierre_k,) * 2)
        self.mascara = None

    def segmentar(self, bgr: np.ndarray) -> np.ndarray:
        p = self.p
        if p.blur_k > 1:
            bgr = cv2.GaussianBlur(bgr, (p.blur_k, p.blur_k), 0)
        if p.metodo == "hsv":
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
            m1 = cv2.inRange(hsv, (p.h_bajo_1, p.s_min, p.v_min), (p.h_alto_1, 255, 255))
            m2 = cv2.inRange(hsv, (p.h_bajo_2, p.s_min, p.v_min), (p.h_alto_2, 255, 255))
            m = cv2.bitwise_or(m1, m2)
        elif p.metodo == "ratio_rgb":
            b, g, r = cv2.split(bgr.astype(np.float32))
            m = ((r > p.ratio_k * g) & (r > p.ratio_k * b) & (r > p.r_min)).astype(np.uint8) * 255
        else:
            gris = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            m = cv2.inRange(gris, p.gris_bajo, p.gris_alto)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self._ko)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self._kc)
        return m

    def procesar(self, bgr: np.ndarray) -> ResultadoObstaculo:
        m = self.segmentar(bgr)
        self.mascara = m
        cnts = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        if not cnts:
            return ResultadoObstaculo()
        c = max(cnts, key=cv2.contourArea)
        area = int(cv2.contourArea(c))
        if area < self.p.area_min_px:
            return ResultadoObstaculo(area_px=area)
        x, y, w, h = cv2.boundingRect(c)
        u_inf, v_inf = x + w / 2.0, float(y + h - 1)
        X, Y = self.cam.pixel_a_suelo(u_inf, v_inf)
        return ResultadoObstaculo(True, float(X), float(Y), area, (x, y, w, h))
