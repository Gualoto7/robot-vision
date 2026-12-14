#!/usr/bin/env python3
"""Genera variantes de iluminación del mundo pista_ovalada.sdf (para el conjunto de imágenes y las pruebas de robustez).

Salidas en worlds/: pista_ovalada_luz_baja.sdf y pista_ovalada_luz_alta.sdf (la base es pista_ovalada.sdf, luz normal).
Uso: python3 generar_mundos.py
"""
from pathlib import Path

W = Path(__file__).resolve().parents[1] / "worlds"
BASE = (W / "pista_ovalada.sdf").read_text(encoding="utf-8")
VARIANTES = {   # nombre: (luz ambiente, luz difusa del sol)
    "luz_baja": ("0.25 0.25 0.25 1", "0.35 0.35 0.35 1"),
    "luz_alta": ("0.95 0.95 0.95 1", "1.0 1.0 1.0 1"),
}
for nombre, (amb, dif) in VARIANTES.items():
    s = BASE.replace("<ambient>0.6 0.6 0.6 1</ambient>", f"<ambient>{amb}</ambient>", 1)
    s = s.replace("<diffuse>0.9 0.9 0.9 1</diffuse>", f"<diffuse>{dif}</diffuse>", 1)
    assert s != BASE
    s = s.replace("<world name=\"pista_ovalada\">", "<world name=\"pista_ovalada\">\n    <!-- Variante " + nombre +
                  " generada por scripts/generar_mundos.py: no editar a mano. -->", 1)
    (W / f"pista_ovalada_{nombre}.sdf").write_text(s, encoding="utf-8")
    print("OK", f"pista_ovalada_{nombre}.sdf")
