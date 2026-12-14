#!/bin/bash
# Construye la imagen robot-vision:humble con el UID/GID del usuario actual.
# Uso: ./construir.sh
set -e
cd "$(dirname "$0")"
docker build \
    --build-arg UID="$(id -u)" \
    --build-arg GID="$(id -g)" \
    -t robot-vision:humble .
echo "Imagen lista: robot-vision:humble"
