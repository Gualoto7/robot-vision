"""Pruebas unitarias de la FSM de rebase y del PID (sin ROS: pytest)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rv_control.fsm_rebase import EntradaFSM, FSMRebase, ParamsFSM  # noqa: E402
from rv_control.pid import PIDDireccion  # noqa: E402

DT = 1 / 30


def entrada(valida=True, offset=0.0, obs=False, dist=float("nan"), lat=0.0):
    return EntradaFSM(valida, -offset, offset, lambda x: -offset, obs, dist, lat)


def test_secuencia_completa_de_rebase():
    f = FSMRebase()
    for _ in range(5):
        assert f.actualizar(DT, entrada(), 0.18).estado == "SEGUIR"
    for d in (0.9, 0.8):                                  # lejos: no inicia
        f.actualizar(DT, entrada(obs=True, dist=d), 0.18)
    assert f.estado == "SEGUIR"
    for _ in range(3):
        s = f.actualizar(DT, entrada(obs=True, dist=0.6, lat=0.02), 0.18)
    assert s.estado == "EVADIR" and f.p_obj < 0           # obstáculo a la izquierda -> pasa por la derecha
    for _ in range(4):
        s = f.actualizar(DT, entrada(), 0.12)
    assert s.estado == "PASAR"
    for _ in range(400):                                  # ~0,92 m a 0,12 m/s
        s = f.actualizar(DT, entrada(offset=f.p_ref), 0.12)
        if s.estado == "RETORNAR":
            break
    assert s.estado == "RETORNAR"
    for _ in range(200):
        s = f.actualizar(DT, entrada(offset=f.p_ref * 0.5), 0.12)
        if s.estado == "SEGUIR":
            break
    assert s.estado == "SEGUIR" and f.rebases_completados == 1


def test_offset_respeta_limites_de_pista():
    p = ParamsFSM()
    f = FSMRebase(p)
    lim = p.semiancho_pista_m - p.semiancho_robot_m
    assert abs(f._offset_rebase(0.0)) <= lim
    assert abs(f._offset_rebase(-0.2)) <= lim


def test_perdida_y_recuperacion():
    f = FSMRebase()
    for _ in range(6):
        s = f.actualizar(DT, entrada(valida=False), 0.1)
    assert s.estado == "PERDIDA" and s.v_ref == f.p.v_busqueda
    for _ in range(2):
        s = f.actualizar(DT, entrada(), 0.05)
    assert s.estado == "SEGUIR"


def test_pid_signo_y_saturacion():
    pid = PIDDireccion()
    v, w = pid.calcular(0.05, DT, 0.18)
    assert w > 0 and 0 < v <= 0.18                        # eje a la izquierda -> gira a la izquierda
    v, w = pid.calcular(5.0, DT, 0.18)
    assert w == pid.p.w_max and v >= pid.p.v_min
