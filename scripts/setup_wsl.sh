#!/usr/bin/env bash
# Ambiente WSL sem sudo (Prática 05.1): extrai o robot_localization e suas
# dependências em ~/ros_overlay e copia este repositório para o workspace
# ~/pratica5_ws, no sistema de arquivos do Linux.
set -euo pipefail

OVERLAY="$HOME/ros_overlay"
DEBDIR="/tmp/rl_debs"
WS="$HOME/pratica5_ws"
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

mkdir -p "$DEBDIR" "$OVERLAY" "$WS/src"

cd "$DEBDIR"
apt-get download \
  ros-humble-robot-localization \
  ros-humble-diagnostic-updater \
  ros-humble-geographic-msgs \
  libgeographic19

for deb in *.deb; do
  echo "EXTRACT $deb"
  dpkg-deb -x "$deb" "$OVERLAY"
done

echo "--- overlay packages ---"
ls "$OVERLAY/opt/ros/humble/share" || true
ls "$OVERLAY/opt/ros/humble/lib/robot_localization" || true
find "$OVERLAY" -name 'ekf_node' -o -name 'libGeographic*' | head

# Copia o repositório para o workspace no ext4 do Linux, onde o colcon é
# mais estável do que em uma pasta montada do Windows.
rsync -a --delete --exclude '.git' --exclude 'scripts' "$REPO/" "$WS/src/meu_robo_description/"

echo "--- package copied ---"
ls "$WS/src/meu_robo_description"
