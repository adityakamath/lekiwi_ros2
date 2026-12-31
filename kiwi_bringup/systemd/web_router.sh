#!/bin/bash
# Zenoh router with WebSocket listeners for the web page. Joins zenohd on 7447.
# Listens on the Tailscale address and localhost only. Waits until Tailscale has an address.
source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash
until ip=$(tailscale ip -4 2>/dev/null) && [ -n "$ip" ]; do sleep 5; done
export ZENOH_CONFIG_OVERRIDE="listen/endpoints=[\"ws/$ip:7582\",\"ws/127.0.0.1:7582\"];connect/endpoints=[\"tcp/127.0.0.1:7447\"];scouting/multicast/enabled=false"
exec ros2 run rmw_zenoh_cpp rmw_zenohd
