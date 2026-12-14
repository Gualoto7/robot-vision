"""Genera las figuras del artículo (pipeline y trayectoria) en docs/articulo/figuras/."""
import csv
import math
import sys
from pathlib import Path

import cv2
import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "herramientas"))
sys.path.insert(0, str(RAIZ / "ros2_ws/src/rv_perception"))
from sintetico import ILUMINACIONES, L_RECTA, R_EJE, eje, pose_robot, renderizar  # noqa: E402
from rv_perception.camera_model import CameraModel  # noqa: E402
from rv_perception.lane_detector import DetectorPista  # noqa: E402
from rv_perception.obstacle_detector import DetectorObstaculo  # noqa: E402

OUT = RAIZ / "docs/articulo/figuras"


def pipeline():
    cam = CameraModel()
    pose = pose_robot(0.7, 0.04, 0.08)
    x, y, _ = eje(1.35)
    img = renderizar(cam, pose, (x, y, 0.10), ILUMINACIONES[1], 8, False, np.random.default_rng(3))
    do, dp = DetectorObstaculo(cam), DetectorPista(cam)
    for _ in range(3):
        ro = do.procesar(img)
        rp = dp.procesar(img, cv2.dilate(do.mascara, np.ones((7, 7), np.uint8)))
    vis = img.copy()
    cv2.line(vis, (0, dp.v_sup), (319, dp.v_sup), (120, 120, 120), 1)
    for u, v, _x, _y, k in rp.puntos:
        cv2.circle(vis, (int(u), int(v)), 3, (0, 220, 0) if k == "L" else (255, 140, 0), -1)
    for xx in np.linspace(0.25, 0.85, 20):
        u, v = cam.suelo_a_pixel(xx, rp.a + rp.b * xx + rp.c * xx * xx)
        if np.isfinite(u):
            cv2.circle(vis, (int(u), int(v)), 2, (0, 255, 255), -1)
    bx, by, bw, bh = ro.bbox
    cv2.rectangle(vis, (bx, by), (bx + bw, by + bh), (255, 0, 255), 2)
    cv2.putText(vis, f"{ro.distancia_m:.2f} m", (bx - 10, by - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 0, 255), 1)
    panel = lambda m: cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
    sep = np.full((240, 6, 3), 255, np.uint8)
    fila = np.hstack([img, sep, panel(dp.mascara), sep, panel(do.mascara), sep, vis])
    cv2.imwrite(str(OUT / "pipeline.png"), fila)


def trayectoria():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    col = {"SEGUIR": "#257de0", "EVADIR": "#f47230", "PASAR": "#00b894", "RETORNAR": "#f2a600"}
    import json
    ruta = RAIZ / "resultados/lazo_cerrado/E2_normal_obst_recta_r1.csv"
    ob = json.loads(ruta.with_suffix(".json").read_text())["obstaculo"]
    xo, yo = ob["x"], ob["y"]
    R = list(csv.DictReader(open(ruta)))
    X = np.array([float(r["x"]) for r in R]); Y = np.array([float(r["y"]) for r in R])
    E = [r["estado"] for r in R]
    fig, ax = plt.subplots(figsize=(3.5, 1.55), dpi=300)
    x0, x1 = xo - 1.6, min(xo + 1.2, 1.5)
    xs = np.linspace(x0, x1, 50)
    for d, ls in ((0.0, (0, (4, 3))), (0.30, "-"), (-0.30, "-")):
        ax.plot(xs, np.full_like(xs, -1 + d), color="#9c9c9c" if d == 0 else "#202020",
                lw=0.6 if d == 0 else 1.2, ls=ls, zorder=1)
    ax.add_patch(plt.Rectangle((xo - 0.05, yo - 0.05), 0.10, 0.10, color="#c0392b", zorder=3))
    ax.annotate("obstáculo", (xo, yo - 0.06), (xo + 0.12, -1.25), fontsize=6, color="#202020",
                arrowprops=dict(arrowstyle="-", lw=0.5, color="#606060"))
    m = (X > x0) & (X < x1) & (Y < -0.5)
    idx = np.where(m)[0]
    ini = idx[0]
    for i in range(idx[0] + 1, idx[-1] + 2):
        if i > idx[-1] or E[i] != E[ini]:
            seg = slice(ini, min(i + 1, idx[-1] + 1))
            ax.plot(X[seg], Y[seg], color=col.get(E[ini], "#6a4ce2"), lw=2, solid_capstyle="round", zorder=4)
            xm = X[seg].mean(); ym = Y[seg].mean()
            ax.text(xm, ym + (0.07 if E[ini] != "SEGUIR" else -0.11) if ini != idx[0] else ym - 0.11,
                    E[ini], fontsize=5.5, ha="center", color="#202020", zorder=5)
            ini = i
    ax.set_xlim(x0, x1); ax.set_ylim(-1.38, -0.62)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)", fontsize=6); ax.set_ylabel("y (m)", fontsize=6)
    ax.tick_params(labelsize=5.5, length=2, color="#9c9c9c")
    for s in ax.spines.values():
        s.set_color("#c8c8c8"); s.set_linewidth(0.5)
    fig.tight_layout(pad=0.2)
    fig.savefig(OUT / "trayectoria_E2.pdf")
    fig.savefig(OUT / "trayectoria_E2.png")


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    pipeline()
    trayectoria()
    print("figuras listas")
