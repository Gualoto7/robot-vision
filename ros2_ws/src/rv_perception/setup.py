from glob import glob

from setuptools import setup

paquete = "rv_perception"
setup(
    name=paquete,
    version="1.0.0",
    packages=[paquete],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{paquete}"]),
        (f"share/{paquete}", ["package.xml"]),
        (f"share/{paquete}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Gualoto, Macas, Cantos",
    description="Percepción visual Robot-Vision",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "visor_camara = rv_perception.visor_camara:main",   # ejemplo del entorno base
            "percepcion = rv_perception.percepcion_node:main",
        ],
    },
)
