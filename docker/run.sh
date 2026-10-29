#!/usr/bin/env bash
# Start (or re-create) the erp_noetic container, build the workspace and drop into bash.
#   docker/run.sh                 # catkin_make then bash
#   BUILD=0 docker/run.sh         # skip catkin_make
#   LOGS=/data/dz_logs docker/run.sh
# Host repo  -> /ws/src/erp42 (bind mount; edits on the host are live in the container)
# Host logs  -> /ws/logs       (default: <repo>/docker/logs)
# build/devel persist in named volumes (erp_noetic_build / erp_noetic_devel) so rebuilds are incremental.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "${HERE}/.." && pwd)"
IMAGE="${IMAGE:-erp42_noetic:latest}"
NAME="${NAME:-erp_noetic}"
LOGS="${LOGS:-${HERE}/logs}"
BUILD="${BUILD:-1}"
mkdir -p "${LOGS}"

if docker ps --format '{{.Names}}' | grep -qx "${NAME}"; then
  echo "[run.sh] ${NAME} is already running -> attaching a shell (use docker/exec.sh for more)"
  exec docker exec -it "${NAME}" bash
fi
docker rm -f "${NAME}" >/dev/null 2>&1 || true

# X11 for rviz/rqt (run `xhost +local:docker` once on the host)
X11=()
if [ -n "${DISPLAY:-}" ] && [ -d /tmp/.X11-unix ]; then
  X11=(-e "DISPLAY=${DISPLAY}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw -e QT_X11_NO_MITSHM=1)
fi
GPU=()
if command -v nvidia-smi >/dev/null 2>&1 && docker info 2>/dev/null | grep -qi nvidia; then
  GPU=(--gpus all)
fi

exec docker run -it --rm \
  --name "${NAME}" \
  --net=host --privileged \
  -e BUILD="${BUILD}" -e JOBS="${JOBS:-}" \
  -e ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}" \
  -v /dev:/dev \
  -v "${REPO}:/ws/src/erp42" \
  -v "${LOGS}:/ws/logs" \
  -v erp_noetic_build:/ws/build \
  -v erp_noetic_devel:/ws/devel \
  "${X11[@]}" "${GPU[@]}" \
  "${IMAGE}" bash
