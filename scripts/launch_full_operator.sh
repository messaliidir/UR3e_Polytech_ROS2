#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROBOT_IP="${1:-192.168.0.5}"
CAMERA_URL="http://${ROBOT_IP}:4242/current.jpg?type=color"

cd "$ROOT_DIR"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "Erreur: ROS 2 Humble est introuvable dans /opt/ros/humble."
  exit 1
fi

if [ ! -f install/setup.bash ]; then
  echo "Erreur: install/setup.bash est absent."
  echo "Lancez d'abord : ./scripts/build_workspace.sh"
  exit 1
fi

source /opt/ros/humble/setup.bash
source install/setup.bash

if command -v ping >/dev/null 2>&1; then
  if ! ping -c 1 -W 1 "$ROBOT_IP" >/dev/null 2>&1; then
    echo "Attention: le robot ne repond pas au ping sur $ROBOT_IP."
    echo "Le lancement continue quand meme, mais verifiez le reseau si le driver echoue."
  fi
fi

exec ros2 launch ur3e_operator_interface ur3e_full_operator.launch.py \
  robot_ip:="$ROBOT_IP" \
  camera_url:="$CAMERA_URL"

