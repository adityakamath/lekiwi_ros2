#!/usr/bin/env bash
# Install the robot's boot services (needs sudo). Run it once from anywhere:
#   sudo lekiwi_bringup/systemd/install-services.sh [user]      (default user: the one running sudo)
# Uninstall: sudo systemctl disable --now lekiwi-launch-manager lekiwi-web-router
set -eo pipefail
src=$(cd "$(dirname "$0")" && pwd)
user=${1:-${SUDO_USER:-$USER}}
for u in zenohd lekiwi-web-router lekiwi-launch-manager; do
  # zenohd.service already installed by hand? keep it, the units below only need its name
  [ "$u" = zenohd ] && [ -e /etc/systemd/system/zenohd.service ] && continue
  sed -e "s|@USER@|$user|g" -e "s|@SRC@|$src|g" "$src/$u.service" > "/etc/systemd/system/$u.service"
done
chmod +x "$src"/*.sh
systemctl daemon-reload
systemctl enable --now zenohd lekiwi-web-router lekiwi-launch-manager
