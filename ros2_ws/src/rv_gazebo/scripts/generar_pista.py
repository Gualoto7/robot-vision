#!/usr/bin/env python3
"""Genera la pista ovalada del simulador a partir de sus medidas.

Salidas (en el paquete rv_gazebo):
    models/pista/materials/textures/pista.png   textura: fondo negro con dos líneas blancas
    models/pista/model.sdf                      plano del tamaño de la textura
    config/pista.yaml                           medidas y geometría del eje (verdad para medir el error lateral)

Geometría (en metros, origen en el centro del óvalo, x a lo largo de las rectas):
    eje del carril: dos rectas de longitud RECTA en y = ±RADIO, unidas por semicircunferencias de radio RADIO
    centradas en (±RECTA/2, 0); las líneas blancas están a ±ANCHO/2 del eje.
Las medidas por omisión son de REFERENCIA; las de la pista física se publican en el AVAC.

Uso: python3 generar_pista.py [--ancho 0.60] [--linea 0.025] [--radio 1.0] [--recta 3.0] [--res 250]
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

PAQ = Path(__file__).resolve().parents[1]


def distancia_al_eje(x, y, recta, radio):
    """Distancia con signo de (x, y) al eje del carril (positiva hacia fuera del óvalo)."""
    mitad = recta / 2
    cx = np.clip(x, -mitad, mitad)          # punto más cercano del segmento central
    return np.hypot(x - cx, y) - radio


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ancho", type=float, default=0.60, help="distancia entre los centros de las líneas (m)")
    ap.add_argument("--linea", type=float, default=0.025, help="ancho de cada línea blanca (m)")
    ap.add_argument("--radio", type=float, default=1.0, help="radio del eje en las curvas (m)")
    ap.add_argument("--recta", type=float, default=3.0, help="longitud de cada recta (m)")
    ap.add_argument("--margen", type=float, default=1.6, help="margen negro alrededor (m); la cámara elegida ve hasta 3,7 m")
    ap.add_argument("--res", type=int, default=250, help="píxeles por metro de la textura")
    a = ap.parse_args()

    ext_x = a.recta + 2 * (a.radio + a.ancho / 2 + a.margen)
    ext_y = 2 * (a.radio + a.ancho / 2 + a.margen)
    w, h = int(round(ext_x * a.res)), int(round(ext_y * a.res))
    # centro de cada píxel en metros: columna → x creciente, fila → y decreciente (vista desde arriba)
    xs = (np.arange(w) + 0.5) / a.res - ext_x / 2
    ys = ext_y / 2 - (np.arange(h) + 0.5) / a.res
    X, Y = np.meshgrid(xs, ys)
    d = distancia_al_eje(X, Y, a.recta, a.radio)
    blanco = (np.abs(np.abs(d) - a.ancho / 2) <= a.linea / 2)
    img = np.where(blanco, 255, 8).astype(np.uint8)

    tex = PAQ / "models/pista/materials/textures/pista.png"
    tex.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(tex), img)

    (PAQ / "models/pista/model.sdf").write_text(f"""<?xml version="1.0" ?>
<!-- Generado por scripts/generar_pista.py: no editar a mano. -->
<sdf version="1.8">
  <model name="pista">
    <static>true</static>
    <link name="suelo">
      <collision name="col">
        <geometry><plane><normal>0 0 1</normal><size>{ext_x:.4f} {ext_y:.4f}</size></plane></geometry>
      </collision>
      <visual name="vis">
        <geometry><plane><normal>0 0 1</normal><size>{ext_x:.4f} {ext_y:.4f}</size></plane></geometry>
        <material>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
          <pbr><metal>
            <albedo_map>model://pista/materials/textures/pista.png</albedo_map>
            <roughness>1.0</roughness><metalness>0.0</metalness>
          </metal></pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""", encoding="utf-8")

    (PAQ / "config/pista.yaml").write_text(f"""# Generado por scripts/generar_pista.py: medidas de la pista (REFERENCIA, a ajustar a la pista física)
pista:
  ancho_entre_lineas: {a.ancho}     # m, entre los centros de las líneas
  ancho_linea: {a.linea}            # m
  radio_eje: {a.radio}              # m, radio del eje del carril en las curvas
  longitud_recta: {a.recta}         # m
  extension: [{ext_x:.4f}, {ext_y:.4f}]   # m, tamaño del plano texturizado (x, y)
  resolucion_textura: {a.res}       # píxeles por metro
  # Eje: rectas en y = ±radio_eje para |x| <= longitud_recta/2; semicircunferencias centradas en (±longitud_recta/2, 0).
  # Distancia con signo al eje: hypot(x - clip(x, -L/2, L/2), y) - radio_eje (positiva hacia fuera).
""", encoding="utf-8")
    print(f"Pista {ext_x:.2f} × {ext_y:.2f} m, textura {w} × {h} px ({a.res} px/m), "
          f"línea de {a.linea * a.res:.1f} px; {np.count_nonzero(blanco)} píxeles blancos")


if __name__ == "__main__":
    main()
