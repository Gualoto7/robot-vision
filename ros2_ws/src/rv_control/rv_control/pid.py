"""Controlador PID de dirección (sección 9).

e = y_centro(x_anticipación) + p_ref       [m]  (+ => girar a la izquierda)
w = Kp·e + Ki·∫e + Kd·de/dt                 [rad/s], saturado a ±w_max
v = v_ref · (1 − k_reduccion·|w|/w_max)     reduce la velocidad en curvas

Derivada filtrada (paso bajo de primer orden) y anti-windup por saturación.
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class ParamsPID:
    kp: float = 2.2
    ki: float = 0.10
    kd: float = 0.12
    w_max: float = 1.5
    tau_d: float = 0.10          # constante del filtro de la derivada, s
    integral_max: float = 0.5
    k_reduccion: float = 0.5
    v_min: float = 0.04

    @classmethod
    def desde_parametros(cls, p: dict) -> "ParamsPID":
        return cls(**{k: p[k] for k in cls.__dataclass_fields__ if k in p})


class PIDDireccion:
    def __init__(self, p: ParamsPID | None = None):
        self.p = p or ParamsPID()
        self.reiniciar()

    def reiniciar(self) -> None:
        self._i = 0.0
        self._e_prev = None
        self._d = 0.0

    def calcular(self, e: float, dt: float, v_ref: float) -> tuple[float, float]:
        p = self.p
        dt = max(dt, 1e-3)
        if self._e_prev is not None:
            d_raw = (e - self._e_prev) / dt
            a = dt / (p.tau_d + dt)
            self._d += a * (d_raw - self._d)
        self._e_prev = e
        i_nuevo = max(-p.integral_max, min(p.integral_max, self._i + e * dt))
        w = p.kp * e + p.ki * i_nuevo + p.kd * self._d
        if abs(w) < p.w_max:              # anti-windup: integra solo sin saturación
            self._i = i_nuevo
        w = max(-p.w_max, min(p.w_max, w))
        v = v_ref * (1.0 - p.k_reduccion * abs(w) / p.w_max)
        v = max(min(p.v_min, v_ref), v)
        return v, w
