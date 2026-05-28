#!/usr/bin/env bash
source ~/fb_stacker_ws/install/setup.bash 
set -euo pipefail

SERVICE="/set_lift_height"
TYPE="example_interfaces/srv/SetHeight"
VALUES=(0.0 0.18 1.55 1.57)


for i in $(seq 1 108); do
  target="${VALUES[$RANDOM % ${#VALUES[@]}]}"
  echo "[$(date +%T)] ($i/108) Setting height to $target"
  ros2 service call "$SERVICE" "$TYPE" "{height: $target}"
  # Pause 11 seconds between calls, skip after the last one
  if [[ $i -lt 108 ]]; then
    sleep 12
  fi
done