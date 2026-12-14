"""Máquina de estados finitos de navegación y rebase (sección 10).

Estados:
  SEGUIR    sigue el eje de la pista (p_ref = 0)
  EVADIR    obstáculo confirmado a d <= d_inicio: se desplaza al carril libre
  PASAR     el obstáculo salió del campo de visión: mantiene el desplazamiento
            hasta recorrer la distancia estimada visualmente (última distancia
            medida + largo del obstáculo + medio robot + margen)
  RETORNAR  vuelve gradualmente al eje; termina con una condición VISUAL:
            robot centrado (|offset| < tol) con la pista válida N cuadros
  PERDIDA   pista no válida N cuadros: reduce velocidad y gira hacia el último
            lado conocido hasta volver a ver la pista

No depende de ROS: lo usan el nodo de decisión y la simulación offline.
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class ParamsFSM:
    d_inicio_m: float = 0.70          # distancia para iniciar el rebase
    d_max_valida_m: float = 1.5       # descarta detecciones más lejanas
    n_confirmacion: int = 3           # cuadros consecutivos para confirmar el obstáculo
    n_sin_obstaculo: int = 4          # cuadros sin verlo para pasar a PASAR
    semiancho_pista_m: float = 0.2875   # eje -> borde interior de la línea
    semiancho_robot_m: float = 0.085    # vehículo de 16,5 cm de ancho total
    semiancho_obst_m: float = 0.05
    largo_obst_m: float = 0.10
    largo_robot_m: float = 0.20
    margen_lateral_m: float = 0.05
    margen_paso_m: float = 0.12
    v_nominal: float = 0.18           # m/s
    v_rebase: float = 0.12
    v_busqueda: float = 0.05
    w_busqueda: float = 0.6           # rad/s
    tasa_offset: float = 0.30         # m/s, limita el cambio de p_ref
    tol_retorno_m: float = 0.03
    n_retorno: int = 5
    n_pista_perdida: int = 6
    n_pista_recuperada: int = 2

    @classmethod
    def desde_parametros(cls, p: dict) -> "ParamsFSM":
        return cls(**{k: p[k] for k in cls.__dataclass_fields__ if k in p})


@dataclass
class EntradaFSM:
    valida: bool
    y_centro: float          # eje a la distancia de anticipación
    offset: float            # robot respecto del eje en x=0 (+ izquierda)
    eje_en: callable         # función x -> y del eje
    obs_det: bool
    obs_dist: float
    obs_lat: float


@dataclass
class SalidaFSM:
    estado: str
    p_ref: float
    v_ref: float
    w_busqueda: float = 0.0


class FSMRebase:
    def __init__(self, p: ParamsFSM | None = None):
        self.p = p or ParamsFSM()
        self.estado = "SEGUIR"
        self.p_ref = 0.0
        self.p_obj = 0.0
        self._c_obs = 0
        self._c_sin_obs = 0
        self._c_sin_pista = 0
        self._c_pista = 0
        self._c_ret = 0
        self._d_ult = 0.0
        self._d_restante = 0.0
        self._recorrido = 0.0
        self._previo = "SEGUIR"
        self._lado_ult = 1.0
        self.rebases_completados = 0
        self.eventos: list[tuple[str, str]] = []

    # ------------------------------------------------------------------ #
    def _cambiar(self, nuevo: str) -> None:
        if nuevo != self.estado:
            self.eventos.append((self.estado, nuevo))
            self.estado = nuevo

    def _obstaculo_en_pista(self, e: EntradaFSM) -> tuple[bool, float]:
        if not e.obs_det or not math.isfinite(e.obs_dist) or e.obs_dist > self.p.d_max_valida_m:
            return False, 0.0
        rel = e.obs_lat - (e.eje_en(e.obs_dist) if e.valida else 0.0)
        return abs(rel) <= self.p.semiancho_pista_m + self.p.semiancho_obst_m, rel

    def _offset_rebase(self, rel: float) -> float:
        p = self.p
        holgura = p.semiancho_obst_m + p.semiancho_robot_m + p.margen_lateral_m
        # se pasa por el lado con más espacio libre
        obj = rel - holgura if rel >= 0 else rel + holgura
        lim = p.semiancho_pista_m - p.semiancho_robot_m - 0.01
        return max(-lim, min(lim, obj))

    def actualizar(self, dt: float, e: EntradaFSM, v_actual: float) -> SalidaFSM:
        p = self.p
        en_pista, rel = self._obstaculo_en_pista(e)
        self._c_obs = self._c_obs + 1 if en_pista else 0
        self._c_sin_obs = 0 if e.obs_det else self._c_sin_obs + 1
        if e.valida:
            self._c_sin_pista, self._c_pista = 0, self._c_pista + 1
            if abs(e.y_centro) > 0.02:
                self._lado_ult = math.copysign(1.0, e.y_centro)
        else:
            self._c_sin_pista, self._c_pista = self._c_sin_pista + 1, 0

        # transición global a PERDIDA (en PASAR se continúa por la estimación)
        if (self.estado in ("SEGUIR", "EVADIR", "RETORNAR")
                and self._c_sin_pista >= p.n_pista_perdida):
            self._previo = self.estado
            self._cambiar("PERDIDA")

        v_ref, w_bus = p.v_nominal, 0.0
        if self.estado == "SEGUIR":
            self.p_obj = 0.0
            if self._c_obs >= p.n_confirmacion and e.obs_dist <= p.d_inicio_m:
                self.p_obj = self._offset_rebase(rel)
                self._d_ult = e.obs_dist
                self._cambiar("EVADIR")
        if self.estado == "EVADIR":
            v_ref = p.v_rebase
            if en_pista:
                self._d_ult = e.obs_dist
            if self._c_sin_obs >= p.n_sin_obstaculo:
                self._d_restante = self._d_ult + p.largo_obst_m + p.largo_robot_m / 2 + p.margen_paso_m
                self._recorrido = 0.0
                self._cambiar("PASAR")
        elif self.estado == "PASAR":
            v_ref = p.v_rebase
            self._recorrido += max(0.0, v_actual) * dt
            if self._c_obs >= p.n_confirmacion:          # vuelve a verlo: seguir evadiendo
                self._d_ult = e.obs_dist
                self._cambiar("EVADIR")
            elif self._recorrido >= self._d_restante and e.valida:
                self.p_obj = 0.0
                self._c_ret = 0
                self._cambiar("RETORNAR")
        elif self.estado == "RETORNAR":
            v_ref = p.v_rebase
            self.p_obj = 0.0
            centrado = e.valida and abs(self.p_ref) < 0.005 and abs(e.offset) < p.tol_retorno_m
            self._c_ret = self._c_ret + 1 if centrado else 0
            if self._c_ret >= p.n_retorno:
                self.rebases_completados += 1
                self._cambiar("SEGUIR")
        elif self.estado == "PERDIDA":
            v_ref, w_bus = p.v_busqueda, p.w_busqueda * self._lado_ult
            if self._c_pista >= p.n_pista_recuperada:
                self._cambiar(self._previo)

        paso = p.tasa_offset * dt
        self.p_ref += max(-paso, min(paso, self.p_obj - self.p_ref))
        return SalidaFSM(self.estado, self.p_ref, v_ref, w_bus)
