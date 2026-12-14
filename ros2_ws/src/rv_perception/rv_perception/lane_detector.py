"""Detección de las líneas blancas y estimación de la trayectoria.

Pipeline (sección 8 del documento):
  1. Escala de grises + suavizado gaussiano            (Unidad 2: filtrado)
  2. Segmentación de las líneas (método configurable)  (Unidad 2: umbral, morfología)
       - 'fijo'         umbral global fijo
       - 'otsu'         umbral de Otsu en la ROI
       - 'clahe_otsu'   ecualización adaptativa del histograma + Otsu
       - 'tophat_otsu'  top-hat blanco morfológico + Otsu
       - 'adaptativo'   umbral adaptativo por media local (seleccionado)
  3. Apertura morfológica para eliminar ruido
  4. Barrido de N filas de la ROI: tramos blancos -> candidatos a línea
  5. Proyección de cada candidato al suelo con el modelo de cámara
  6. Asignación de cada candidato a la línea izquierda o derecha según la
     predicción del cuadro anterior (continuidad temporal)
  7. Ajuste robusto de cada línea por mínimos cuadrados: y = a + b·x (+ c·x²);
     el eje es el promedio de ambas o una línea desplazada media separación
  8. Salidas: error lateral (m) a la distancia de anticipación y ángulo (rad)

Este módulo no depende de ROS: se prueba con pytest y con el banco sintético.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cv2
import numpy as np

from .camera_model import CameraModel

METODOS = ("fijo", "otsu", "clahe_otsu", "tophat_otsu", "adaptativo")


@dataclass
class ParamsPista:
    metodo: str = "adaptativo"
    umbral_fijo: int = 180
    umbral_minimo: int = 25        # piso para Otsu si la ROI no tiene líneas
    blur_k: int = 5
    tophat_k: int = 41             # ancho del elemento estructurante (px), > ancho de línea
    clahe_clip: float = 2.0
    adapt_bloque: int = 31
    adapt_c: int = -12
    apertura_k: int = 3
    n_filas: int = 14
    x_lejos_m: float = 0.85        # fila superior de la ROI (distancia en el suelo)
    ancho_pista_m: float = 0.575   # entre bordes interiores (0,60 m entre centros − 0,025)
    ancho_linea_m: float = 0.025   # ancho de la línea blanca (rv_gazebo/config/pista.yaml)
    tol_ancho: float = 0.25        # tolerancia relativa del emparejamiento
    ancho_linea_max_m: float = 0.09
    salto_max_m: float = 0.22      # máximo salto aceptado frente a la predicción
    min_puntos: int = 4            # puntos totales para aceptar la estimación
    min_puntos_linea: int = 3      # puntos mínimos para ajustar una línea
    x_anticipacion_m: float = 0.45  # distancia de anticipación para el error lateral
    residuo_max_m: float = 0.05
    grado_max: int = 2             # 1: recta, 2: parábola

    @classmethod
    def desde_parametros(cls, p: dict) -> "ParamsPista":
        return cls(**{k: p[k] for k in cls.__dataclass_fields__ if k in p})


@dataclass
class ResultadoPista:
    valida: bool = False
    y_centro_m: float = 0.0     # posición lateral del eje de la pista a x_anticipacion (+ izquierda)
    offset_robot_m: float = 0.0  # posición del robot respecto del eje en x = 0 (+ izquierda)
    angulo_rad: float = 0.0     # orientación del eje respecto del robot (+ izquierda)
    n_puntos: int = 0
    n_lineas: int = 0           # 2 si predominan filas con ambas líneas
    puntos: list = field(default_factory=list)   # (u, v, X, Y, nl) para depuración
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0


class DetectorPista:
    def __init__(self, cam: CameraModel, p: ParamsPista | None = None):
        self.cam = cam
        self.p = p or ParamsPista()
        if self.p.metodo not in METODOS:
            raise ValueError(f"metodo debe ser uno de {METODOS}")
        self._clahe = cv2.createCLAHE(clipLimit=self.p.clahe_clip, tileGridSize=(8, 8))
        self._k_top = cv2.getStructuringElement(cv2.MORPH_RECT, (self.p.tophat_k, 1))
        k = max(1, self.p.apertura_k)
        self._k_open = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
        self.reiniciar()  # polinomios (a, b, c) previos de la línea izquierda y derecha
        self._filas = self._calcular_filas()
        self.mascara = None

    # ------------------------------------------------------------------ #
    def _calcular_filas(self) -> np.ndarray:
        h = self.cam.alto_px
        # fila cuyo punto central del suelo está a x_lejos_m
        vs = np.arange(h)
        X, _ = self.cam.pixel_a_suelo(np.full(h, self.cam.cx), vs)
        validas = np.where(np.isfinite(X) & (X <= self.p.x_lejos_m))[0]
        v_sup = int(validas.min()) if len(validas) else h // 2
        v_inf = h - 3
        self.v_sup = v_sup
        return np.linspace(v_inf, v_sup, self.p.n_filas).astype(int)

    def segmentar(self, gris: np.ndarray) -> np.ndarray:
        p = self.p
        roi = gris[self.v_sup:, :]
        if p.blur_k > 1:
            roi = cv2.GaussianBlur(roi, (p.blur_k, p.blur_k), 0)
        if p.metodo == "fijo":
            _, m = cv2.threshold(roi, p.umbral_fijo, 255, cv2.THRESH_BINARY)
        elif p.metodo == "adaptativo":
            m = cv2.adaptiveThreshold(roi, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                      cv2.THRESH_BINARY, p.adapt_bloque, p.adapt_c)
        else:
            if p.metodo == "clahe_otsu":
                base = self._clahe.apply(roi)
            elif p.metodo == "tophat_otsu":
                base = cv2.morphologyEx(roi, cv2.MORPH_TOPHAT, self._k_top)
            else:
                base = roi
            t, _ = cv2.threshold(base, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            t = max(t, p.umbral_minimo)
            _, m = cv2.threshold(base, t, 255, cv2.THRESH_BINARY)
        if p.apertura_k > 1:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self._k_open)
        mascara = np.zeros_like(gris)
        mascara[self.v_sup:, :] = m
        return mascara

    # ------------------------------------------------------------------ #
    @staticmethod
    def _tramos(fila: np.ndarray):
        b = (fila > 0).astype(np.int8)
        d = np.diff(np.concatenate(([0], b, [0])))
        ini = np.where(d == 1)[0]
        fin = np.where(d == -1)[0]  # exclusivo
        return ini, fin

    def procesar(self, bgr_o_gris: np.ndarray, mascara_excluir: np.ndarray | None = None
                 ) -> ResultadoPista:
        p = self.p
        gris = (cv2.cvtColor(bgr_o_gris, cv2.COLOR_BGR2GRAY)
                if bgr_o_gris.ndim == 3 else bgr_o_gris)
        m = self.segmentar(gris)
        if mascara_excluir is not None:
            m[mascara_excluir > 0] = 0
        self.mascara = m

        sep = p.ancho_pista_m + p.ancho_linea_m      # separación entre centros de línea
        polL, polR = self._prev                      # polinomios previos de cada línea
        lin = {"L": ([], []), "R": ([], [])}
        pts = []
        for v in self._filas:
            ini, fin = self._tramos(m[v])
            if len(ini) == 0:
                continue
            uc = (ini + fin - 1) / 2.0
            vv = np.full(len(ini), float(v))
            Xc, Yc = self.cam.pixel_a_suelo(uc, vv)
            _, Yi = self.cam.pixel_a_suelo(ini.astype(float), vv)
            _, Yf = self.cam.pixel_a_suelo((fin - 1).astype(float), vv)
            ok = np.isfinite(Xc) & (np.abs(Yi - Yf) <= p.ancho_linea_max_m)
            if not ok.any():
                continue
            x_fila = float(np.median(Xc[ok]))
            pred = {"L": _eval(polL, x_fila), "R": _eval(polR, x_fila)}
            mejor = {}
            for u, y in zip(uc[ok], Yc[ok]):
                for k in ("L", "R"):
                    e = abs(y - pred[k])
                    if e <= p.salto_max_m and (k not in mejor or e < mejor[k][1]):
                        mejor[k] = (y, e, u)
            # una misma detección no puede ser ambas líneas
            if "L" in mejor and "R" in mejor and mejor["L"][0] - mejor["R"][0] < (1 - p.tol_ancho) * sep:
                k_peor = "L" if mejor["L"][1] > mejor["R"][1] else "R"
                del mejor[k_peor]
            for k, (y, _, u) in mejor.items():
                lin[k][0].append(x_fila)
                lin[k][1].append(y)
                pts.append((float(u), int(v), x_fila, float(y), k))

        r = ResultadoPista(puntos=pts)
        fits = {}
        for k in ("L", "R"):
            xs, ys = np.array(lin[k][0]), np.array(lin[k][1])
            if len(xs) >= p.min_puntos_linea:
                pol = self._ajustar(xs, ys, np.ones_like(xs), p.grado_max)
                res = np.abs(ys - _eval(pol, xs))
                okr = res <= p.residuo_max_m
                if okr.sum() >= p.min_puntos_linea and okr.sum() < len(xs):
                    pol = self._ajustar(xs[okr], ys[okr], np.ones(int(okr.sum())), p.grado_max)
                fits[k] = pol
        n_tot = len(lin["L"][0]) + len(lin["R"][0])
        if not fits or n_tot < p.min_puntos:
            self._perdidas += 1
            if self._perdidas > 5:
                self.reiniciar()
            return r
        self._perdidas = 0
        # eje de la pista: cada línea desplazada media separación a lo largo de su
        # normal (exacto también en curvas) y, si hay dos, el promedio de ambas
        xs_m = np.linspace(0.0, p.x_lejos_m, 12)
        cand = []
        if "L" in fits:
            cand.append(_desplazar(fits["L"], -sep / 2, xs_m))
        if "R" in fits:
            cand.append(_desplazar(fits["R"], +sep / 2, xs_m))
        cen = tuple(float(np.mean([c_[i] for c_ in cand])) for i in range(3))
        self._prev = (fits.get("L", _desplazar(cen, +sep / 2, xs_m)),
                      fits.get("R", _desplazar(cen, -sep / 2, xs_m)))
        r.n_lineas = len(fits)
        a, b, c = cen
        r.valida = True
        r.a, r.b, r.c = a, b, c
        r.y_centro_m = _eval(cen, p.x_anticipacion_m)
        r.offset_robot_m = -a
        r.angulo_rad = math.atan(b)
        r.n_puntos = n_tot
        return r

    @staticmethod
    def _ajustar(xs, ys, ws, grado_max=2):
        """Mínimos cuadrados ponderados: recta, o parábola si hay datos suficientes
        (las curvas de 1 m de radio se ven curvas dentro de la ROI)."""
        if np.ptp(xs) < 1e-3:
            return float(np.average(ys, weights=ws)), 0.0, 0.0
        grado = 2 if (grado_max >= 2 and len(xs) >= 6 and np.ptp(xs) > 0.30) else 1
        cols = [np.ones_like(xs), xs] + ([xs ** 2] if grado == 2 else [])
        A = np.vstack(cols).T * np.sqrt(ws)[:, None]
        sol, *_ = np.linalg.lstsq(A, ys * np.sqrt(ws), rcond=None)
        return float(sol[0]), float(sol[1]), float(sol[2]) if grado == 2 else 0.0

    def reiniciar(self) -> None:
        sep = self.p.ancho_pista_m + self.p.ancho_linea_m
        self._prev = ((sep / 2, 0.0, 0.0), (-sep / 2, 0.0, 0.0))
        self._perdidas = 0


def _eval(pol, x):
    a, b, c = pol
    return a + b * x + c * x ** 2


def _desplazar(pol, d, xs):
    """Curva paralela a y = pol(x) desplazada d metros a lo largo de su normal
    izquierda (d > 0 hacia la izquierda); se reajusta como parábola."""
    a, b, c = pol
    y = a + b * xs + c * xs ** 2
    dy = b + 2 * c * xs
    n = np.sqrt(1 + dy ** 2)
    xo = xs - d * dy / n
    yo = y + d / n
    sol = np.polyfit(xo, yo, 2)
    return float(sol[2]), float(sol[1]), float(sol[0])
