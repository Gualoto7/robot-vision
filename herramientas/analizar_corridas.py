"""Calcula las métricas del plan de validación a partir de los CSV de corridas.

Sirve igual para los CSV del nodo `metricas` (Gazebo, con /verdad/odometria) y
para los de `sim_lazo_cerrado.py`. La verdad de terreno se usa SOLO para medir.

Métricas por corrida:
  - error lateral real respecto del eje (media en SEGUIR, máximo, % del ancho)  RNF-02
  - salidas de pista (rueda más allá de la línea)                              RF-08
  - FPS (tasa de mensajes de percepción) y tiempo de procesamiento             RNF-01
  - % de detección del obstáculo en cuadros donde es visible (0,25–1,0 m)       RNF-03
  - rebase exitoso: pasa el obstáculo, sin colisión, sin salida y vuelve a SEGUIR
Si junto a un CSV existe un .json con {"obstaculo": {"x", "y", "lado_m"}}, se usa esa
posición del obstáculo para esa corrida (si no, la de config/pista.yaml).
Salida: resultados/<prefijo>_corridas.csv, <prefijo>_resumen.csv y una tabla LaTeX.

Uso:
  python3 herramientas/analizar_corridas.py resultados/gazebo/*.csv --prefijo gazebo
  python3 herramientas/analizar_corridas.py resultados/lazo_cerrado/*.csv --prefijo lazo_cerrado
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "herramientas"))
sys.path.insert(0, str(RAIZ / "ros2_ws/src/rv_perception"))
from sintetico import L_RECTA, R_EJE, lateral_mundo, s_de_punto  # noqa: E402
from rv_perception.camera_model import CameraModel  # noqa: E402

PERIMETRO = 2 * L_RECTA + 2 * math.pi * R_EJE


def a_marco_pista(x, y, cfg):
    p = cfg["pista"]
    c, s = math.cos(math.radians(-p["yaw_deg"])), math.sin(math.radians(-p["yaw_deg"]))
    dx, dy = x - p["centro_x"], y - p["centro_y"]
    xp, yp = c * dx - s * dy, s * dx + c * dy
    if p.get("sentido", "antihorario") == "horario":
        yp = -yp
    return xp, yp


def analizar(ruta: Path, cfg: dict, cam: CameraModel) -> dict:
    with open(ruta) as f:
        R = list(csv.DictReader(f))
    if not R:
        return {}
    t = np.array([float(r["t"]) for r in R])
    X = np.array([float(r["x"]) for r in R])
    Y = np.array([float(r["y"]) for r in R])
    TH = np.array([float(r["yaw"]) for r in R])
    est = [r["estado"] for r in R]
    det = np.array([int(float(r["obs_det"])) for r in R])
    tproc = np.array([float(r["t_proc_ms"]) for r in R])
    pista, rob, ob = cfg["pista"], cfg["robot"], cfg.get("obstaculo")
    lat = np.empty(len(R))
    s_arr = np.empty(len(R))
    for i in range(len(R)):
        xp, yp = a_marco_pista(X[i], Y[i], cfg)
        lat[i] = lateral_mundo(xp, yp)
        s_arr[i] = s_de_punto(xp, yp)
    abs_lat = np.abs(lat)
    seg = np.array([e == "SEGUIR" for e in est])
    lim = pista["ancho_m"] / 2 + pista["ancho_linea_m"]
    fuera = abs_lat + rob["semiancho_m"] > lim
    salidas = int(np.sum(np.diff(np.concatenate(([0], fuera.astype(int)))) == 1))
    dts = np.diff(t)
    fps = float(1.0 / np.median(dts)) if len(dts) else float("nan")
    s_unw = np.unwrap(s_arr / PERIMETRO * 2 * math.pi) / (2 * math.pi) * PERIMETRO
    res = dict(corrida=ruta.stem, escenario=re.sub(r"_r\d+$", "", ruta.stem),
               duracion_s=float(t[-1] - t[0]), recorrido_m=float(s_unw[-1] - s_unw[0]),
               e_medio_cm=100 * float(abs_lat[seg].mean()) if seg.any() else float("nan"),
               e_max_cm=100 * float(abs_lat.max()),
               salidas=salidas, fps=fps, t_proc_ms=float(tproc.mean()),
               t_proc_p95_ms=float(np.percentile(tproc, 95)),
               deteccion_pct=float("nan"), rebase_ok=float("nan"), colision=0,
               pista_valida_pct=100 * float(np.mean([int(float(r["valida"])) for r in R])))
    # % del ancho de la pista entre centros de línea (60 cm), como en RNF-02
    res["e_medio_pct"] = res["e_medio_cm"] / (100 * (pista["ancho_m"] + pista["ancho_linea_m"])) * 100
    if ob:
        # visibilidad real del obstáculo (borde cercano dentro de la imagen y 0,25–1,0 m)
        lado = ob["lado_m"]
        vis = np.zeros(len(R), bool)
        col = np.zeros(len(R), bool)
        for i in range(len(R)):
            c, s = math.cos(TH[i]), math.sin(TH[i])
            ox = c * (ob["x"] - X[i]) + s * (ob["y"] - Y[i])
            oy = -s * (ob["x"] - X[i]) + c * (ob["y"] - Y[i])
            xn = ox - lado / 2
            u, v = cam.suelo_a_pixel(xn, oy)
            vis[i] = (0.25 <= xn <= 1.0 and np.isfinite(u) and 0 <= u < cam.ancho_px
                      and 0 <= v < cam.alto_px)
            col[i] = (abs(ox) < rob["semilargo_m"] + lado / 2 and abs(oy) < rob["semiancho_m"] + lado / 2)
        res["deteccion_pct"] = 100 * float(det[vis].mean()) if vis.any() else float("nan")
        res["colision"] = int(col.any())
        xo, yo = a_marco_pista(ob["x"], ob["y"], cfg)
        s_ob = s_de_punto(xo, yo)
        # índice en que el robot rebasa el obstáculo por primera vez
        rel = (s_arr - s_ob + PERIMETRO / 2) % PERIMETRO - PERIMETRO / 2
        cruces = np.where((rel[:-1] < 0) & (rel[1:] >= 0) & (np.abs(rel[1:]) < 0.5))[0]
        ok = False
        if len(cruces):
            i0 = cruces[0]
            ventana = (rel > -1.2) & (rel < 1.5)
            volvio = any(e == "SEGUIR" for e in est[i0:]) and any(
                est[j] == "SEGUIR" and est[j - 1] == "RETORNAR" for j in range(i0, len(est)))
            ok = (not col.any()) and (not fuera[ventana].any()) and volvio
        res["rebase_ok"] = float(ok)
    return res


def fmt(x, nd=1):
    return "--" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"


def ftex(x, nd=1):
    """Formato LaTeX con coma decimal."""
    return fmt(x, nd).replace(".", "{,}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--pista", default=str(RAIZ / "config/pista.yaml"))
    ap.add_argument("--prefijo", default="corridas")
    ap.add_argument("--sin-obstaculo", default="sin_obst",
                    help="subcadena del nombre de escenarios sin obstáculo")
    a = ap.parse_args()
    cfg = yaml.safe_load(open(a.pista))
    cam = CameraModel()
    filas = []
    for ruta in sorted(Path(p) for p in a.csv):
        c = dict(cfg)
        lateral = ruta.with_suffix(".json")         # pose del obstáculo de esta corrida, si existe
        if lateral.exists():
            c = {**cfg, **json.loads(lateral.read_text())}
        if a.sin_obstaculo in ruta.stem:
            c = {**cfg, "obstaculo": None}
        r = analizar(ruta, c, cam)
        if r:
            filas.append(r)
            print(f"{r['corrida']:32s} e_med={fmt(r['e_medio_cm'],2)} cm  e_max={fmt(r['e_max_cm'],1)}  "
                  f"salidas={r['salidas']}  det={fmt(r['deteccion_pct'])}%  rebase={r['rebase_ok']}  "
                  f"col={r['colision']}  fps={fmt(r['fps'])}  tproc={fmt(r['t_proc_ms'],2)} ms")
    out = RAIZ / "resultados"
    out.mkdir(exist_ok=True)
    with open(out / f"{a.prefijo}_corridas.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(filas[0]))
        w.writeheader()
        w.writerows(filas)
    grupos = defaultdict(list)
    for r in filas:
        grupos[r["escenario"]].append(r)
    resumen, tex = [], []
    for esc, F in grupos.items():
        def ms(k):
            v = np.array([f[k] for f in F], float)
            v = v[np.isfinite(v)]
            return (float(v.mean()), float(v.std(ddof=1)) if len(v) > 1 else 0.0) if len(v) else (float("nan"), 0.0)
        d = dict(escenario=esc, n=len(F))
        for k in ("e_medio_cm", "e_medio_pct", "e_max_cm", "salidas", "deteccion_pct", "rebase_ok",
                  "fps", "t_proc_ms"):
            d[k], d[k + "_std"] = ms(k)
        d["colisiones"] = int(sum(f["colision"] for f in F))
        resumen.append(d)
        reb = "--" if math.isnan(d["rebase_ok"]) else f"{100 * d['rebase_ok']:.0f}"
        tex.append(f"{esc.split('_')[0]} & {d['n']} & {ftex(d['e_medio_cm'],2)}$\\pm${ftex(d['e_medio_cm_std'],2)} & "
                   f"{ftex(d['e_medio_pct'],1)} & {ftex(d['e_max_cm'],1)} & {ftex(d['salidas'],1)} & "
                   f"{ftex(d['deteccion_pct'],1)} & {reb} & {ftex(d['t_proc_ms'],1)} \\\\")
    with open(out / f"{a.prefijo}_resumen.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(resumen[0]))
        w.writeheader()
        w.writerows(resumen)
    carpeta = RAIZ / "docs/articulo/tablas"
    carpeta.mkdir(parents=True, exist_ok=True)
    (carpeta / f"{a.prefijo}.tex").write_text(
        "\\begin{tabular}{@{}lrrrrrrrr@{}}\n\\toprule\n"
        "Esc. & n & $\\bar e$ (cm) & \\% ancho & $e_{max}$ & Salidas & Det. (\\%) & Rebase (\\%) & t (ms) \\\\\n"
        "\\midrule\n" + "\n".join(tex) + "\n\\bottomrule\n\\end{tabular}\n", encoding="utf-8")
    print(f"\nResumen -> resultados/{a.prefijo}_resumen.csv, tabla -> docs/articulo/tablas/{a.prefijo}.tex")


if __name__ == "__main__":
    main()
