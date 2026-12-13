"""Pruebas unitarias de la percepción (se ejecutan sin ROS: pytest)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

RAIZ = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(RAIZ / "herramientas"))

from rv_perception.camera_model import CameraModel  # noqa: E402
from rv_perception.lane_detector import METODOS, DetectorPista, ParamsPista  # noqa: E402
from rv_perception.obstacle_detector import DetectorObstaculo  # noqa: E402
from sintetico import ILUMINACIONES, centro_en_robot, eje, pose_robot, renderizar  # noqa: E402

CAM = CameraModel()


def test_ida_y_vuelta_pixel_suelo():
    u, v = np.array([10.0, 160.0, 300.0]), np.array([230.0, 150.0, 200.0])
    X, Y = CAM.pixel_a_suelo(u, v)
    u2, v2 = CAM.suelo_a_pixel(X, Y)
    assert np.allclose(u, u2, atol=1e-6) and np.allclose(v, v2, atol=1e-6)


def test_huella_ve_ambas_lineas():
    # a la distancia de anticipación (0,45 m) se deben ver ambas líneas (0,66 m) con margen
    _, y_izq = CAM.pixel_a_suelo(0, CAM.suelo_a_pixel(0.45, 0.0)[1])
    assert 2 * y_izq > 0.66 + 0.20


@pytest.mark.parametrize("off", [-0.10, 0.0, 0.08])
def test_error_lateral_en_recta(off):
    pose = pose_robot(1.0, off, 0.0)
    img = renderizar(CAM, pose)
    det = DetectorPista(CAM)
    for _ in range(3):
        r = det.procesar(img)
    assert r.valida
    assert abs(r.y_centro_m - centro_en_robot(pose, 0.45)) < 0.015
    assert abs(r.offset_robot_m - off) < 0.03


def test_signo_del_angulo():
    det = DetectorPista(CAM)
    for _ in range(3):
        r = det.procesar(renderizar(CAM, pose_robot(1.0, 0.0, 0.2)))   # robot girado a la izquierda
    assert r.angulo_rad < -0.1                                         # la pista "gira" a la derecha


def test_metodo_invalido():
    with pytest.raises(ValueError):
        DetectorPista(CAM, ParamsPista(metodo="magia"))


@pytest.mark.parametrize("ilum", ILUMINACIONES, ids=lambda i: i.nombre)
def test_obstaculo_detectado_y_distancia(ilum):
    pose = pose_robot(1.0, 0.0, 0.0)
    x, y, _ = eje(1.6)
    r = DetectorObstaculo(CAM).procesar(renderizar(CAM, pose, (x, y, 0.10), ilum))
    assert r.detectado
    assert abs(r.distancia_m - 0.55) < 0.04


def test_sin_obstaculo_no_hay_falso_positivo():
    for il in ILUMINACIONES:
        assert not DetectorObstaculo(CAM).procesar(renderizar(CAM, pose_robot(1.0, 0, 0), None, il)).detectado
