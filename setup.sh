#!/usr/bin/env bash

set -eo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"

echo "========================================"
echo " Instalación del proyecto RobotsMoviles"
echo "========================================"

# Comprobar ROS 2 Jazzy
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo "ERROR: ROS 2 Jazzy no está instalado."
    exit 1
fi

# Comprobar uv
if ! command -v uv &> /dev/null; then
    echo "ERROR: uv no está instalado."
    exit 1
fi

echo "[1/5] Instalando dependencias de ROS 2..."

sudo apt update

sudo apt install -y \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-nav2-simple-commander \
    ros-jazzy-slam-toolbox \
    ros-jazzy-cv-bridge \
    ros-jazzy-yasmin \
    ros-jazzy-yasmin-ros \
    ros-jazzy-yasmin-viewer \
    ros-jazzy-py-trees \
    ros-jazzy-py-trees-ros \
    python3-colcon-common-extensions

echo "[2/5] Creando entorno virtual..."

if [ ! -d .venv ]; then
    uv venv --python /usr/bin/python3.12 --system-site-packages
fi

echo "[3/5] Instalando dependencias de Python..."

uv sync --locked

source .venv/bin/activate
source /opt/ros/jazzy/setup.bash

echo "[4/5] Compilando paquete ROS 2..."

python -m colcon build \
    --symlink-install \
    --base-paths patrulla_frutas \
    --packages-select patrulla_frutas

source install/setup.bash

echo "[5/5] Ejecutando pruebas unitarias..."

(
    cd patrulla_frutas
    python -m pytest test/ -v
)

echo "========================================"
echo " Instalación completada correctamente"
echo " Ejecuta: source activate.sh"
echo "========================================"
