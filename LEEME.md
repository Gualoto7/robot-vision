# Robot-Vision · entorno base

Entorno de simulación de la Parte 1 del proyecto integrador (Visión por Computador, UPS).

```bash
cd docker
./construir.sh                              # una vez: crea la imagen robot-vision:humble
./ejecutar.sh bash /rv/docker/verificar.sh  # comprueba el entorno
./ejecutar.sh --gui                         # trabajar (la carpeta queda en /rv)
```

Guía completa: `Guia-Entorno-Base.pdf`.
