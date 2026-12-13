"""Modelo de cámara pinhole inclinada sobre el plano del suelo (Unidad 1).

Convierte píxeles de la imagen en puntos del suelo y viceversa. Permite
expresar el error lateral y la distancia al obstáculo en metros, que es lo
que exigen los requisitos RF-03, RF-04 y RNF-02.

Marco del robot (REP-103): X hacia adelante, Y hacia la izquierda, Z hacia
arriba, con origen en el suelo bajo el eje de las ruedas.
Marco óptico de la cámara: x a la derecha, y hacia abajo, z hacia adelante.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class CameraModel:
    ancho_px: int = 320           # resolución de procesamiento
    alto_px: int = 240
    hfov_deg: float = 90.0        # campo de visión horizontal
    altura_m: float = 0.25        # altura del centro óptico sobre el suelo
    inclinacion_deg: float = 25.0  # inclinación hacia abajo respecto de la horizontal
    adelanto_m: float = 0.08      # posición X de la cámara respecto del origen del robot

    def __post_init__(self) -> None:
        self.f = (self.ancho_px / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
        self.cx = self.ancho_px / 2.0
        self.cy = self.alto_px / 2.0
        th = math.radians(self.inclinacion_deg)
        self._s, self._c = math.sin(th), math.cos(th)

    # ------------------------------------------------------------------ #
    def pixel_a_suelo(self, u, v):
        """Píxel(es) -> punto(s) del suelo (X, Y) en metros, marco del robot.

        Devuelve NaN para los píxeles por encima del horizonte.
        """
        u = np.asarray(u, dtype=np.float64)
        v = np.asarray(v, dtype=np.float64)
        xn = (u - self.cx) / self.f
        yn = (v - self.cy) / self.f
        den = self._s + yn * self._c
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(den > 1e-6, self.altura_m / den, np.nan)
        X = t * (self._c - yn * self._s) + self.adelanto_m
        Y = -t * xn
        return X, Y

    def suelo_a_pixel(self, X, Y, Z=0.0):
        """Punto(s) 3D del marco del robot -> píxel (u, v). z_opt<=0 -> NaN."""
        X = np.asarray(X, dtype=np.float64) - self.adelanto_m
        Y = np.asarray(Y, dtype=np.float64)
        Zc = np.asarray(Z, dtype=np.float64) - self.altura_m
        x_o = -Y
        y_o = -self._s * X - self._c * Zc
        z_o = self._c * X - self._s * Zc
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.where(z_o > 1e-6, self.cx + self.f * x_o / z_o, np.nan)
            v = np.where(z_o > 1e-6, self.cy + self.f * y_o / z_o, np.nan)
        return u, v

    # ------------------------------------------------------------------ #
    def huella(self):
        """Distancias visibles en el suelo (borde inferior, centro) y ancho
        visible en el borde inferior. Útil para justificar la cámara."""
        x_min, _ = self.pixel_a_suelo(self.cx, self.alto_px - 1)
        x_c, _ = self.pixel_a_suelo(self.cx, self.cy)
        _, y_izq = self.pixel_a_suelo(0, self.alto_px - 1)
        horizonte_v = self.cy - self.f * self._s / self._c
        return {
            "x_min_m": float(x_min),
            "x_centro_m": float(x_c),
            "ancho_inferior_m": float(2 * y_izq),
            "horizonte_v_px": float(horizonte_v),
        }

    @classmethod
    def desde_parametros(cls, p: dict) -> "CameraModel":
        claves = {k: p[k] for k in cls.__dataclass_fields__ if k in p}
        return cls(**claves)
