#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "Erreur: ROS 2 Humble est introuvable dans /opt/ros/humble."
  echo "Installez ROS 2 Humble sur Ubuntu 22.04 avant de continuer."
  exit 1
fi

if [ ! -d src ]; then
  echo "Erreur: le dossier src/ est absent dans $ROOT_DIR."
  echo "Dezippez l'archive Forge a la racine du workspace."
  exit 1
fi

source /opt/ros/humble/setup.bash

if ! command -v rosdep >/dev/null 2>&1; then
  echo "Erreur: rosdep est absent. Installez python3-rosdep ou ros-dev-tools."
  exit 1
fi

if ! command -v colcon >/dev/null 2>&1; then
  echo "Erreur: colcon est absent. Installez python3-colcon-common-extensions."
  exit 1
fi

echo "Installation des dependances ROS..."
rosdep update
rosdep install --from-paths src --ignore-src -r -y

echo "Construction du workspace..."
colcon build --symlink-install

echo
echo "Build termine."
echo "Avant de lancer le robot, executez :"
echo "  source install/setup.bash"
echo "Puis :"
echo "  ros2 launch ur3e_operator_interface ur3e_full_operator.launch.py"

