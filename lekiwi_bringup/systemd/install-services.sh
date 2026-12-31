#!/usr/bin/env bash
# Install all boot services of the robot: the Zenoh router, the web WebSocket router and the launch manager.
#   lekiwi_bringup/systemd/install-services.sh [--cleanup]      run it as yourself, not with sudo: it asks for sudo itself
# It also removes the old `@reboot` cron lines for the web router and the launch manager.
# --cleanup also frees disk space and stops a service nobody uses: the old powerlog copy, the journal above 100 MB, lttng-sessiond.
# Uninstall: sudo systemctl disable --now ros2-launch-manager lekiwi-web-router
set -eo pipefail
[ "$(id -u)" -ne 0 ] || { echo "Run this without sudo; it asks for sudo itself." >&2; exit 2; }
src=$(cd "$(dirname "$0")" && pwd)
checkout=$(cd "$src/../.." && pwd)                       # the lekiwi_ros2 checkout, wherever it is
if ! command -v ros2 >/dev/null; then                    # a plain ssh shell has no ROS
  source "/opt/ros/${ROS_DISTRO:-lyrical}/setup.bash"
  source "$checkout/../../install/setup.bash"
fi
sudo -v
for u in zenohd lekiwi-web-router; do
  # zenohd.service already installed by hand? keep it, the units below only need its name
  [ "$u" = zenohd ] && [ -e /etc/systemd/system/zenohd.service ] && continue
  sed -e "s|@USER@|$USER|g" -e "s|@SRC@|$src|g" "$src/$u.service" | sudo tee "/etc/systemd/system/$u.service" >/dev/null
done
chmod +x "$src"/*.sh
# the manager writes its own unit; root has no ros2 and sudo drops the environment, so we make the text and place it
RMW_IMPLEMENTATION=rmw_zenoh_cpp ros2 run ros2_launch_manager cli install --dry-run \
  --config "$checkout/lekiwi_bringup/config/launch_manager.yaml" --env ROS_LOG_DIR=/dev/shm/ros_log --env LEKIWI_ROS2="$checkout" \
  | sudo tee /etc/systemd/system/ros2-launch-manager.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable zenohd lekiwi-web-router ros2-launch-manager
sudo systemctl restart zenohd lekiwi-web-router ros2-launch-manager
# the old cron lines would start both a second time
if crontab -l 2>/dev/null | grep -q "^@reboot.*\(kiwi_web_router\|launch_manager\)\.sh"; then
  crontab -l | grep -v "^@reboot.*\(kiwi_web_router\|launch_manager\)\.sh" | crontab -
  echo "removed the old @reboot cron lines"
fi
if [ "$1" = --cleanup ]; then
  sudo rm -f /var/log/pi-powerlog.csv.1
  sudo journalctl --vacuum-size=100M
  sudo systemctl disable --now lttng-sessiond || true
fi
sleep 5
systemctl status zenohd lekiwi-web-router ros2-launch-manager --no-pager | grep -E "^●|Active:"
