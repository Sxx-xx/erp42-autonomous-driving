#!/usr/bin/env bash
# Build the Noetic image. The build context is a tar of the repository root (third_party/ and the package.xml files
# are needed for the third-party clone + rosdep), excluding .git, build artefacts, bags and docker/logs.
#   docker/build.sh [--no-cache]
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "${HERE}/.." && pwd)"
IMAGE="${IMAGE:-erp42_noetic:latest}"
if ! docker buildx version >/dev/null 2>&1; then
  echo "[build.sh] docker buildx not installed -> using the legacy builder (DOCKER_BUILDKIT=0)"
  export DOCKER_BUILDKIT=0
fi
tar -C "${REPO}" -cf - \
    --exclude=./.git --exclude=./docker/logs --exclude='*/build' --exclude='*/devel' --exclude='*/install' \
    --exclude='*/__pycache__' --exclude='*.bag' --exclude='*.pt' --exclude='*.pth' --exclude='*.zip' . \
  | docker build "$@" -t "${IMAGE}" -f docker/Dockerfile -
echo "built ${IMAGE}"
