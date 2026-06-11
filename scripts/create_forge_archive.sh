#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARCHIVE_PATH="${1:-$ROOT_DIR/UR3e_Polytech_ROS2_forge_$(date +%Y%m%d).zip}"

cd "$ROOT_DIR"

if ! command -v zip >/dev/null 2>&1; then
  echo "Erreur: la commande zip est absente."
  echo "Installez-la avec : sudo apt install zip"
  exit 1
fi

zip -r "$ARCHIVE_PATH" \
  README.md \
  UR3_ros2.repos \
  .gitmodules \
  docs \
  scripts \
  src \
  -x ".git" \
  -x ".git/*" \
  -x "*/.git" \
  -x "*/.git/*" \
  -x "build/*" \
  -x "install/*" \
  -x "log/*" \
  -x "*/__pycache__/*" \
  -x "*/.pytest_cache/*" \
  -x "*.pyc" \
  -x "*.swp" \
  -x ".DS_Store"

echo "Archive Forge creee : $ARCHIVE_PATH"
echo "Elle contient src/, docs/, scripts/, README.md et UR3_ros2.repos."
echo "Elle ne contient pas build/, install/, log/ ni les dossiers .git internes."

