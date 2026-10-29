#!/usr/bin/env bash
# Open another shell in the running erp_noetic container (ROS + devel space sourced by .bashrc).
#   docker/exec.sh                      # interactive bash
#   docker/exec.sh roslaunch dz_shadow dz_shadow.launch mode:=manual ...
set -euo pipefail
NAME="${NAME:-erp_noetic}"
if ! docker ps --format '{{.Names}}' | grep -qx "${NAME}"; then
  echo "container ${NAME} is not running; start it with docker/run.sh" >&2; exit 1
fi
if [ $# -eq 0 ]; then
  exec docker exec -it "${NAME}" bash
else
  exec docker exec -it "${NAME}" bash -ic "$*"
fi
