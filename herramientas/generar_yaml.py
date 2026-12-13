"""Genera los YAML de parámetros a partir de los valores por defecto del código,
para que configuración y código no se desalineen. Uso: python3 herramientas/generar_yaml.py"""
import sys
from dataclasses import fields
from pathlib import Path

RAIZ = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RAIZ / "ros2_ws/src/rv_perception"))
sys.path.insert(0, str(RAIZ / "ros2_ws/src/rv_control"))
from rv_perception.camera_model import CameraModel
from rv_perception.lane_detector import ParamsPista
from rv_perception.obstacle_detector import ParamsObstaculo
from rv_control.fsm_rebase import ParamsFSM
from rv_control.pid import ParamsPID


def val(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, float):
        return repr(float(v))          # siempre con punto decimal (ROS2 exige el tipo exacto)
    if isinstance(v, str):
        return f'"{v}"'
    return str(v)


def bloque(prefijo, cls, ind="    "):
    """Parámetros anidados: prefijo: {campo: valor} -> nombre ROS «prefijo.campo»."""
    return f"{ind}{prefijo}:\n" + "\n".join(f"{ind}  {f.name}: {val(f.default)}" for f in fields(cls))


cab = ("# Generado por herramientas/generar_yaml.py a partir del código.\n"
       "# Los decimales deben llevar punto (p. ej. 90.0): ROS 2 rechaza un entero en un parámetro float.\n")
per = (cab + "# La sección camara.* DEBE coincidir con la cámara del URDF (rv_description).\n"
       "percepcion:\n  ros__parameters:\n"
       '    topico_imagen: "/camera/image_raw"\n    publicar_depuracion: true\n'
       "    dilatacion_obstaculo_px: 7\n    prueba:\n      ruido_sigma: 0.0\n      ganancia: 1.0\n"
       + bloque("camara", CameraModel) + "\n" + bloque("pista", ParamsPista) + "\n"
       + bloque("obstaculo", ParamsObstaculo) + "\n")
ctl = (cab + "decision:\n  ros__parameters:\n" + bloque("fsm", ParamsFSM) + "\n"
       "control:\n  ros__parameters:\n    timeout_s: 0.5\n    habilitado: true\n" + bloque("pid", ParamsPID) + "\n")
(RAIZ / "ros2_ws/src/rv_perception/config/percepcion.yaml").write_text(per, encoding="utf-8")
(RAIZ / "ros2_ws/src/rv_control/config/control.yaml").write_text(ctl, encoding="utf-8")
print("YAML generados")
