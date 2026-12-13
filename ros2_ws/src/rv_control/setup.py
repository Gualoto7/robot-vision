from glob import glob

from setuptools import setup

paquete = "rv_control"
setup(
    name=paquete,
    version="1.0.0",
    packages=[paquete],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{paquete}"]),
        (f"share/{paquete}", ["package.xml"]),
        (f"share/{paquete}/config", glob("config/*.yaml")),
        (f"share/{paquete}/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Gualoto, Macas, Cantos",
    description="Decisión, control y métricas Robot-Vision",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            # Si el entorno base trae nodos de ejemplo (p. ej. avance_constante), conserve aquí sus líneas.
            "decision = rv_control.decision_node:main",
            "control = rv_control.control_node:main",
            "metricas = rv_control.metricas_node:main",
        ],
    },
)
