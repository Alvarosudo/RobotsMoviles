#!/usr/bin/env bash

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source "$PROJECT_DIR/.venv/bin/activate"
source /opt/ros/jazzy/setup.bash

if [ -f "$PROJECT_DIR/install/setup.bash" ]; then
    source "$PROJECT_DIR/install/setup.bash"
fi

echo "Entorno RobotsMoviles activado"
echo "Python: $(python --version)"
echo "ROS: $ROS_DISTRO"
