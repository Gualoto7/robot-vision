"""Banco de pruebas offline del pipeline de percepción (sin Gazebo).

Compara las técnicas de la Unidad 2 para segmentar las líneas y detectar el
obstáculo bajo iluminación baja / normal / alta, ruido gaussiano y sombra
lateral, con verdad de terreno exacta. Genera:
  resultados/banco_lineas.csv, resultados/banco_obstaculo.csv,
  resultados/resumen_banco.json y docs/articulo/tablas/*.tex

Uso:  python3 herramientas/banco_pruebas.py [--n 15] [--semilla 7]
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "herramientas"))
sys.path.insert(0, str(RAIZ / "ros2_ws/src/rv_perception"))

from sintetico import (ILUMINACIONES, L_RECTA, R_EJE, centro_en_robot, eje, es_curva,  # noqa: E402
                       obstaculo_en_robot, pose_robot, renderizar)
from rv_perception.camera_model import CameraModel  # noqa: E402
from rv_perception.lane_detector import METODOS, DetectorPista, ParamsPista  # noqa: E402
from rv_perception.obstacle_detector import (METODOS as METODOS_OBS,  # noqa: E402
                                             DetectorObstaculo, ParamsObstaculo)

RUIDOS = (0.0, 10.0, 25.0)
N_ESTABILIZACION = 3   # cuadros previos (a 30 Hz el robot avanza < 1 cm por cuadro)
ANCHO_PISTA = 0.60
NOMBRES = {"fijo": "Umbral fijo", "otsu": "Otsu", "clahe_otsu": "CLAHE + Otsu",
           "tophat_otsu": "Top-hat + Otsu", "adaptativo": "Umbral adaptativo",
           "hsv": "Umbral HSV", "ratio_rgb": "Dominancia R (RGB)", "gris": "Banda en gris"}


def muestras_pista(rng, n):
    per = 2 * L_RECTA + 2 * math.pi * R_EJE
    out = []
    for il in ILUMINACIONES:
        for ruido in RUIDOS:
            for sombra in (False, True):
                for zona in ("recta", "curva"):
                    k = 0
                    while k < n:
                        s = rng.uniform(0, per)
                        if es_curva(s) != (zona == "curva"):
                            continue
                        out.append(dict(s=s, off=rng.uniform(-0.12, 0.12),
                                        dpsi=rng.uniform(-0.25, 0.25), ilum=il,
                                        ruido=ruido, sombra=sombra, zona=zona))
                        k += 1
    return out


def banco_lineas(cam, rng, n):
    filas = []
    ms = muestras_pista(rng, n)
    imgs = []
    x_look = ParamsPista().x_anticipacion_m
    for m in ms:
        pose = pose_robot(m["s"], m["off"], m["dpsi"])
        m["yc_real"] = centro_en_robot(pose, x_look)
        imgs.append(renderizar(cam, pose, None, m["ilum"], m["ruido"], m["sombra"], rng))
    for metodo in METODOS:
        det = DetectorPista(cam, ParamsPista(metodo=metodo))
        for m, img in zip(ms, imgs):
            det.reiniciar()
            for _ in range(N_ESTABILIZACION):   # simula cuadros consecutivos casi iguales
                det.procesar(img)
            t0 = time.perf_counter()
            r = det.procesar(img)
            dt = (time.perf_counter() - t0) * 1000
            err = abs(r.y_centro_m - m["yc_real"]) if r.valida else float("nan")
            err_off = abs(r.offset_robot_m - m["off"]) if r.valida else float("nan")
            filas.append(dict(metodo=metodo, ilum=m["ilum"].nombre, ruido=m["ruido"],
                              sombra=int(m["sombra"]), zona=m["zona"], off_real=m["off"],
                              off_est=r.offset_robot_m if r.valida else float("nan"),
                              yc_real=m["yc_real"], yc_est=r.y_centro_m if r.valida else float("nan"),
                              valida=int(r.valida), err_m=err, err_off_m=err_off, t_ms=dt))
    return filas


def banco_obstaculo(cam, rng, n):
    per = 2 * L_RECTA + 2 * math.pi * R_EJE
    casos = []
    for il in ILUMINACIONES:
        for ruido in RUIDOS:
            for sombra in (False, True):
                for con in (True, False):
                    for _ in range(n):
                        s = rng.uniform(0, per)
                        pose = pose_robot(s, rng.uniform(-0.08, 0.08), rng.uniform(-0.15, 0.15))
                        obst = None
                        if con:
                            d = rng.uniform(0.40, 1.10)
                            x, y, rumbo = eje(s + d)
                            lat = rng.uniform(-0.12, 0.12)
                            obst = (x - lat * math.sin(rumbo), y + lat * math.cos(rumbo), 0.10)
                        casos.append((pose, obst, il, ruido, sombra))
    imgs = [renderizar(cam, p, o, il, ru, so, rng) for p, o, il, ru, so in casos]
    filas = []
    for metodo in METODOS_OBS:
        det = DetectorObstaculo(cam, ParamsObstaculo(metodo=metodo))
        for (pose, obst, il, ru, so), img in zip(casos, imgs):
            t0 = time.perf_counter()
            r = det.procesar(img)
            dt = (time.perf_counter() - t0) * 1000
            d_real = obstaculo_en_robot(pose, obst)[0] if obst else float("nan")
            filas.append(dict(metodo=metodo, ilum=il.nombre, ruido=ru, sombra=int(so),
                              presente=int(obst is not None), detectado=int(r.detectado),
                              d_real=d_real, d_est=r.distancia_m, t_ms=dt))
    return filas


def tiempo_pipeline(cam, rng, n=300):
    det = DetectorPista(cam)
    obs = DetectorObstaculo(cam)
    pose = pose_robot(1.0, 0.0, 0.0)
    x, y, _ = eje(1.7)
    img = renderizar(cam, pose, (x, y, 0.10), ILUMINACIONES[1], 10, False, rng)
    for _ in range(20):
        det.procesar(img, obs.segmentar(img))
    t0 = time.perf_counter()
    for _ in range(n):
        o = obs.procesar(img)
        det.procesar(img, obs.mascara)
    return (time.perf_counter() - t0) * 1000 / n


def resumir(filas_l, filas_o, t_pipe):
    res = {"lineas": {}, "obstaculo": {}, "pipeline_ms": t_pipe, "pipeline_fps": 1000 / t_pipe}
    for metodo in METODOS:
        F = [f for f in filas_l if f["metodo"] == metodo]
        d = {}
        for clave, sub in [("global", F)] + [(il.nombre, [f for f in F if f["ilum"] == il.nombre])
                                              for il in ILUMINACIONES] + \
                [("recta", [f for f in F if f["zona"] == "recta"]),
                 ("curva", [f for f in F if f["zona"] == "curva"]),
                 ("ruido25", [f for f in F if f["ruido"] == 25.0]),
                 ("sombra", [f for f in F if f["sombra"] == 1])]:
            errs = np.array([f["err_m"] for f in sub if f["valida"]])
            errs_off = np.array([f["err_off_m"] for f in sub if f["valida"]])
            d[clave] = dict(n=len(sub), valida_pct=100 * np.mean([f["valida"] for f in sub]),
                            mae_cm=100 * float(np.mean(errs)) if len(errs) else float("nan"),
                            p95_cm=100 * float(np.percentile(errs, 95)) if len(errs) else float("nan"),
                            mae_off_cm=100 * float(np.mean(errs_off)) if len(errs_off) else float("nan"),
                            ok5_pct=100 * float(np.mean([(f["valida"] and f["err_m"] <= 0.05 * ANCHO_PISTA)
                                                         for f in sub])))
        d["t_ms"] = float(np.mean([f["t_ms"] for f in F]))
        res["lineas"][metodo] = d
    for metodo in METODOS_OBS:
        F = [f for f in filas_o if f["metodo"] == metodo]
        d = {}
        for clave, sub in [("global", F)] + [(il.nombre, [f for f in F if f["ilum"] == il.nombre])
                                              for il in ILUMINACIONES]:
            pos = [f for f in sub if f["presente"]]
            neg = [f for f in sub if not f["presente"]]
            tp = [f for f in pos if f["detectado"]]
            derr = [abs(f["d_est"] - f["d_real"]) for f in tp if np.isfinite(f["d_est"])]
            d[clave] = dict(tpr_pct=100 * len(tp) / max(1, len(pos)),
                            fpr_pct=100 * sum(f["detectado"] for f in neg) / max(1, len(neg)),
                            derr_cm=100 * float(np.mean(derr)) if derr else float("nan"))
        d["t_ms"] = float(np.mean([f["t_ms"] for f in F]))
        res["obstaculo"][metodo] = d
    return res


def fmt(x, nd=1):
    return "--" if (x is None or (isinstance(x, float) and math.isnan(x))) else f"{x:.{nd}f}".replace(".", "{,}")


def tablas_tex(res, carpeta: Path):
    carpeta.mkdir(parents=True, exist_ok=True)
    L = res["lineas"]
    filas = []
    for m in METODOS:
        d = L[m]
        filas.append(f"{NOMBRES[m]} & {fmt(d['global']['valida_pct'])} & {fmt(d['global']['mae_cm'],2)} & "
                     f"{fmt(d['baja']['ok5_pct'])} & {fmt(d['normal']['ok5_pct'])} & {fmt(d['alta']['ok5_pct'])} & "
                     f"{fmt(d['global']['ok5_pct'])} & {fmt(d['t_ms'],2)} \\\\")
    (carpeta / "banco_lineas.tex").write_text(
        "\\begin{tabular}{@{}lrrrrrrr@{}}\n\\toprule\n"
        "Método & Válida & EMA & \\multicolumn{3}{c}{Error $\\le$3\\,cm (\\%)} & Global & t \\\\\n"
        "\\cmidrule(lr){4-6}\n & (\\%) & (cm) & Baja & Normal & Alta & (\\%) & (ms) \\\\\n\\midrule\n"
        + "\n".join(filas) + "\n\\bottomrule\n\\end{tabular}\n", encoding="utf-8")
    O = res["obstaculo"]
    filas = []
    for m in METODOS_OBS:
        d = O[m]
        filas.append(f"{NOMBRES[m]} & {fmt(d['baja']['tpr_pct'])} & {fmt(d['normal']['tpr_pct'])} & "
                     f"{fmt(d['alta']['tpr_pct'])} & {fmt(d['global']['fpr_pct'])} & "
                     f"{fmt(d['global']['derr_cm'],1)} & {fmt(d['t_ms'],2)} \\\\")
    (carpeta / "banco_obstaculo.tex").write_text(
        "\\begin{tabular}{@{}lrrrrrr@{}}\n\\toprule\n"
        "Método & \\multicolumn{3}{c}{Detección (\\%)} & FP & Err. d & t \\\\\n"
        "\\cmidrule(lr){2-4}\n & Baja & Normal & Alta & (\\%) & (cm) & (ms) \\\\\n\\midrule\n"
        + "\n".join(filas) + "\n\\bottomrule\n\\end{tabular}\n", encoding="utf-8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=15, help="muestras por combinación de condiciones")
    ap.add_argument("--semilla", type=int, default=7)
    a = ap.parse_args()
    rng = np.random.default_rng(a.semilla)
    cam = CameraModel()
    salida = RAIZ / "resultados"
    salida.mkdir(exist_ok=True)
    fl = banco_lineas(cam, rng, a.n)
    fo = banco_obstaculo(cam, rng, a.n)
    tp = tiempo_pipeline(cam, rng)
    for nombre, filas in (("banco_lineas.csv", fl), ("banco_obstaculo.csv", fo)):
        with open(salida / nombre, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(filas[0]))
            w.writeheader()
            w.writerows(filas)
    res = resumir(fl, fo, tp)
    res["condiciones"] = dict(n_por_combinacion=a.n, semilla=a.semilla,
                              n_imagenes_lineas=len(fl) // len(METODOS),
                              n_imagenes_obstaculo=len(fo) // len(METODOS_OBS),
                              camara=cam.__dict__ | {}, huella=cam.huella())
    res["condiciones"]["camara"] = {k: v for k, v in cam.__dict__.items() if not k.startswith("_")}
    (salida / "resumen_banco.json").write_text(json.dumps(res, indent=2, ensure_ascii=False))
    tablas_tex(res, RAIZ / "docs/articulo/tablas")
    print(json.dumps({m: {k: res["lineas"][m]["global"][k] for k in ("valida_pct", "mae_cm", "ok5_pct")}
                      | {"t_ms": res["lineas"][m]["t_ms"]} for m in METODOS}, indent=1))
    print(json.dumps({m: res["obstaculo"][m]["global"] | {"t_ms": res["obstaculo"][m]["t_ms"]}
                      for m in METODOS_OBS}, indent=1))
    print("pipeline ms", tp, "fps", 1000 / tp)


if __name__ == "__main__":
    main()
