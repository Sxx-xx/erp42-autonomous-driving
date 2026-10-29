#!/usr/bin/env bash
# Container entrypoint: source ROS (and the devel space when it exists), optionally build, then run the command.
#   BUILD=1  -> run catkin_make in /ws before the command (used by docker/run.sh)
set -e
source /opt/ros/noetic/setup.bash
export ROS_HOME=/ws/logs/ros_home
mkdir -p /ws/logs
if [ "${BUILD:-0}" = "1" ]; then
  cd /ws
  echo "[entrypoint] catkin_make in /ws (src: deps + erp42) ..."
  # Several upstream packages (HesaiLidar_General_ROS SDK lib, gps_umd/gpsd_client, adaptive_clustering) compile
  # against generated message headers without declaring the dependency, so a parallel first pass can fail with
  # '<pkg>/<Msg>.h: No such file'. Keep going (-k) so every message gets generated, then run a second pass.
  J="${JOBS:-$(nproc)}"
  catkin_make -j"$J" -k -DCMAKE_BUILD_TYPE=Release ${CATKIN_ARGS:-} >/ws/logs/catkin_make.pass1.log 2>&1 \
    && echo "[entrypoint] catkin_make OK (pass 1)" \
    || { echo "[entrypoint] pass 1 had errors (header generation order), running pass 2 ..."; \
         catkin_make -j"$J" -DCMAKE_BUILD_TYPE=Release ${CATKIN_ARGS:-} 2>&1 | tail -30 \
         && echo "[entrypoint] catkin_make OK (pass 2)" \
         || echo "[entrypoint] catkin_make FAILED - see /ws/logs/catkin_make.pass1.log and above. Dropping into a shell anyway." >&2; }
fi
[ -f /ws/devel/setup.bash ] && source /ws/devel/setup.bash
exec "$@"
