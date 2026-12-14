"""Genera el video de evidencia de la simulación de lazo cerrado.

Cada cuadro muestra, a la izquierda, la cámara del robot con la percepción anotada
(puntos de las líneas, eje estimado, obstáculo y estado de la FSM) y, a la derecha,
un mapa cenital de la pista con la trayectoria real coloreada por estado.
Uso: python3 herramientas/video_demo.py  ->  resultados/video_evidencia.mp4
"""
from __future__ import annotations

import math
import subprocess
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "herramientas"))
from sim_lazo_cerrado import ESCENARIOS, correr  # noqa: E402
from sintetico import L_RECTA, R_EJE, eje  # noqa: E402

W, H = 1280, 720
CAM_W, CAM_H = 800, 600
COL = {"SEGUIR": (224, 125, 37), "EVADIR": (48, 114, 244), "PASAR": (148, 184, 0),
       "RETORNAR": (0, 166, 242), "PERDIDA": (71, 70, 236)}          # BGR
FUENTE = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FUENTE_B = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
ACELERACION = 2           # se guarda 1 de cada 2 cuadros: video a 2x


def _fuente(negrita, tam):
    """DejaVu en Linux; Arial en Windows; fuente por defecto si no hay ninguna."""
    for nombre in ((FUENTE_B, "arialbd.ttf", "Arial Bold.ttf") if negrita else (FUENTE, "arial.ttf", "Arial.ttf")):
        try:
            return ImageFont.truetype(nombre, tam)
        except OSError:
            continue
    return ImageFont.load_default()


def texto(img, lineas, xy, tam=26, color=(255, 255, 255), negrita=False, centro=False):
    pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
    d = ImageDraw.Draw(pil)
    f = _fuente(negrita, tam)
    x, y = xy
    for ln in lineas if isinstance(lineas, list) else [lineas]:
        w = d.textlength(ln, font=f)
        d.text((x - w / 2 if centro else x, y), ln, font=f, fill=color[::-1])
        y += int(tam * 1.35)
    img[:] = cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR)


class Mapa:
    """Vista cenital fija de la pista (se dibuja una vez)."""

    def __init__(self, ancho=W - CAM_W - 30, alto=CAM_H):
        self.w, self.h = ancho, alto
        self.esc = (ancho - 40) / (L_RECTA + 2 * R_EJE + 0.8)
        self.base = np.full((alto, ancho, 3), 245, np.uint8)
        per = 2 * L_RECTA + 2 * math.pi * R_EJE
        ss = np.linspace(0, per, 900)
        for d, c, g in ((0.0, (190, 190, 190), 1), (0.315, (30, 30, 30), 3), (-0.315, (30, 30, 30), 3)):
            pts = []
            for s in ss:
                x, y, r = eje(s)
                pts.append(self.px(x - d * math.sin(r), y + d * math.cos(r)))
            cv2.polylines(self.base, [np.array(pts, np.int32)], True, c, g, cv2.LINE_AA)

    def px(self, x, y):
        return int(self.w / 2 + x * self.esc), int(self.h / 2 - y * self.esc)

    def dibujar(self, rastro, pose, obst, estado):
        img = self.base.copy()
        if obst is not None:
            a = self.px(obst[0] - 0.05, obst[1] + 0.05)
            b = self.px(obst[0] + 0.05, obst[1] - 0.05)
            cv2.rectangle(img, a, b, (40, 40, 200), -1)
        for (p, q, e) in rastro:
            cv2.line(img, p, q, COL.get(e, (120, 120, 120)), 3, cv2.LINE_AA)
        x, y, th = pose
        tri = [(x + 0.12 * math.cos(th), y + 0.12 * math.sin(th)),
               (x + 0.07 * math.cos(th + 2.5), y + 0.07 * math.sin(th + 2.5)),
               (x + 0.07 * math.cos(th - 2.5), y + 0.07 * math.sin(th - 2.5))]
        cv2.fillPoly(img, [np.array([self.px(*p) for p in tri], np.int32)], (20, 20, 20), cv2.LINE_AA)
        return img


def leyenda(img, x, y):
    for i, (e, c) in enumerate(list(COL.items())[:4]):
        cv2.rectangle(img, (x, y + i * 30), (x + 22, y + i * 30 + 16), c, -1)
        texto(img, e, (x + 32, y + i * 30 - 4), 18, (40, 40, 40))


def tarjeta(lineas, segundos, escritor, sub=None):
    img = np.full((H, W, 3), (40, 28, 20), np.uint8)
    texto(img, lineas, (W // 2, 250), 44, negrita=True, centro=True)
    if sub:
        texto(img, sub, (W // 2, 250 + 62 * len(lineas) + 20), 26, (200, 200, 200), centro=True)
    for _ in range(int(segundos * 30)):
        escritor.write(img)


def escena(nombre, titulo, escritor, s_ini=None, s_fin=None):
    il, ru, so, ob = ESCENARIOS[nombre]
    mapa = Mapa()
    rastro, n, ultimo = [], [0], [None]

    def cb(img, rp, ro, estado, pose, obst, cam):
        p = mapa.px(pose[0], pose[1])
        if ultimo[0] is not None:
            rastro.append((ultimo[0], p, estado))
        ultimo[0] = p
        n[0] += 1
        if n[0] % ACELERACION:
            return
        vis = img.copy()
        for u, v, _x, _y, k in rp.puntos:
            cv2.circle(vis, (int(u), int(v)), 2, (0, 220, 0) if k == "L" else (255, 150, 0), -1)
        if rp.valida:
            for xx in np.linspace(0.25, 0.85, 18):
                u, v = cam.suelo_a_pixel(xx, rp.a + rp.b * xx + rp.c * xx * xx)
                if np.isfinite(u):
                    cv2.circle(vis, (int(u), int(v)), 2, (0, 255, 255), -1)
        if ro.detectado:
            bx, by, bw, bh = ro.bbox
            cv2.rectangle(vis, (bx, by), (bx + bw, by + bh), (255, 0, 255), 2)
        vis = cv2.resize(vis, (CAM_W, CAM_H), interpolation=cv2.INTER_LINEAR)
        cuadro = np.full((H, W, 3), (40, 28, 20), np.uint8)
        cuadro[90:90 + CAM_H, 10:10 + CAM_W] = vis
        cuadro[90:90 + CAM_H, CAM_W + 20:W - 10] = mapa.dibujar(rastro, pose, obst, estado)
        texto(cuadro, titulo, (20, 18), 28, negrita=True)
        texto(cuadro, "Cámara del robot (320×240) · percepción", (20, 56), 18, (200, 200, 200))
        texto(cuadro, "Vista cenital (solo para mostrar)", (CAM_W + 30, 56), 18, (200, 200, 200))
        cv2.rectangle(cuadro, (24, 104), (24 + 230, 140), COL.get(estado, (100, 100, 100)), -1)
        texto(cuadro, f"Estado: {estado}", (34, 106), 22, negrita=True)
        if ro.detectado:
            texto(cuadro, f"Obstáculo a {ro.distancia_m:.2f} m", (24, 150), 22, (255, 0, 255), negrita=True)
        leyenda(cuadro, CAM_W + 40, 110)
        escritor.write(cuadro)

    with tempfile.TemporaryDirectory() as tmp:
        correr(nombre, il, ru, so, ob, 1, Path(tmp), None, cb)


def main():
    salida = RAIZ / "resultados/video_evidencia.mp4"
    with tempfile.TemporaryDirectory() as tmp:
        bruto = str(Path(tmp) / "bruto.mp4")
        vw = cv2.VideoWriter(bruto, cv2.VideoWriter_fourcc(*"mp4v"), 30, (W, H))
        tarjeta(["Robot-Vision · Hito 3", "Vehículo guiado solo por cámara"], 4, vw,
                ["Gualoto · Macas · Cantos — Visión por Computador, UPS",
                 "Simulación de lazo cerrado propia con la pista del entorno base (sin Gazebo) · video a 2x"])
        escenas = [("E2_normal_obst_recta", "E2 · Iluminación normal, obstáculo en el eje"),
                   ("E3_normal_obst_lateral", "E3 · Obstáculo desplazado 8 cm"),
                   ("E4_baja_ruido_obst", "E4 · Iluminación baja + ruido + sombra"),
                   ("E6_normal_ruido25_obst", "E6 · Ruido gaussiano fuerte (σ = 25)")]
        for nombre, titulo in escenas:
            tarjeta([titulo.split(" · ")[0]], 1.5, vw, [titulo.split(" · ")[1]])
            escena(nombre, titulo, vw)
            print("escena lista:", nombre, flush=True)
        tarjeta(["Resultados (30 corridas)"], 6, vw,
                ["Error medio de seguimiento: 3,3–4,3 % del ancho (requisito ≤ 5 %)",
                 "Detección del obstáculo: 100 %   ·   Rebases exitosos: 25/25",
                 "Sin salidas de pista ni colisiones   ·   ≈ 2 ms por cuadro",
                 "github.com/Gualoto7/robot-vision"])
        vw.release()
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", bruto, "-c:v", "libx264",
                        "-preset", "veryfast", "-crf", "26", "-pix_fmt", "yuv420p", str(salida)],
                       check=True)
    print("video:", salida)


if __name__ == "__main__":
    main()
