# ROS 1 Noetic image for the ERP42 stack + dz_shadow (host: Ubuntu 24.04 / ROS 2 Jazzy has no Noetic).
#
#   docker/build.sh            # build the image (context = repository root)
#   docker/run.sh              # catkin_make in /ws and drop into bash (repo mounted at /ws/src/erp42)
#   docker/exec.sh             # second terminal into the running container
#
# The pinned third-party packages (ublox, gps_umd, HesaiLidar_General_ROS, morai_msgs, rtcm_msgs, usb_cam) are
# cloned and patched into the image at /ws/src/deps; the repository itself is bind-mounted at run time.
# scikit-learn is NOT installed (the exported models need 1.9.1, which has no Python 3.8 build):
# dz_shadow runs with model_backend=numpy (config/mlp_dva_weights.json).
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=noetic \
    LANG=C.UTF-8 LC_ALL=C.UTF-8

# ---- system / ROS packages ------------------------------------------------------------------------
# apt deps resolved from the repo's package.xml / CMakeLists plus the pinned third-party packages:
#   adaptive_clustering : pcl_ros, pcl_conversions, libpcl-dev
#   HesaiLidar_General_ROS : libpcap-dev, libyaml-cpp-dev, boost (SDK built in-tree)
#   ublox (KumarRobotics) : rtcm_msgs (source), nmea_msgs, diagnostic_updater, tf, message_filters
#   usb_cam 0.3.6 : libavcodec/libswscale/libv4l, camera_info_manager, image_transport
#   gps_umd / planner : geographiclib (gps_common), robot_localization (optional EKF), python3-serial, utm
#   dz_shadow : python3-numpy, python3-yaml, python3-flask, rostest, rosbag
RUN apt-get update && apt-get install -y --no-install-recommends \
      git curl wget nano vim-tiny less tmux \
      build-essential cmake python3-pip python3-wstool python3-rosdep python3-catkin-tools \
      net-tools iproute2 iputils-ping usbutils tcpdump ethtool \
      libpcap-dev libyaml-cpp-dev libboost-all-dev libpcl-dev \
      libavcodec-dev libavformat-dev libswscale-dev libv4l-dev v4l-utils \
      libgeographic-dev geographiclib-tools \
      ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge ros-noetic-image-transport \
      ros-noetic-image-transport-plugins ros-noetic-camera-info-manager \
      ros-noetic-robot-localization ros-noetic-geographic-msgs \
      ros-noetic-nmea-msgs ros-noetic-diagnostic-updater ros-noetic-tf ros-noetic-message-filters \
      ros-noetic-rosbag ros-noetic-rostest ros-noetic-rviz ros-noetic-rqt-graph ros-noetic-rqt-plot \
      ros-noetic-rqt-topic \
      python3-serial python3-flask python3-numpy python3-yaml python3-opencv python3-scipy \
      python3-matplotlib python3-pil python3-pytest \
    && rm -rf /var/lib/apt/lists/*

# pip-only Python deps of the stack (requirements.txt minus torch/opencv; NO scikit-learn on Python 3.8)
RUN pip3 install --no-cache-dir utm asn1tools

# ---- pinned third-party sources + vehicle patches ------------------------------------------------------
WORKDIR /ws/src
COPY third_party /tmp/third_party
# morai-developergroup/morai_msgs no longer exists on GitHub (404, 2026-10); the same history (commit ab114d8) is at
# MORAI-Autonomous/MORAI-ROS_morai_msgs, so the pinned commit and third_party/patches/morai_msgs.patch still apply.
RUN sed -i 's#https://github.com/morai-developergroup/morai_msgs.git#https://github.com/MORAI-Autonomous/MORAI-ROS_morai_msgs.git#' \
      /tmp/third_party/dependencies.rosinstall \
 && GIT_TERMINAL_PROMPT=0 wstool init deps /tmp/third_party/dependencies.rosinstall \
 && /tmp/third_party/apply_patches.sh /ws/src/deps

# ---- rosdep over the third-party sources and a build-time copy of the repository ---------------------
# (the copy is removed again; the live repository is bind-mounted at /ws/src/erp42 by docker/run.sh)
COPY . /tmp/erp42
RUN apt-get update \
 && (rosdep update --rosdistro noetic --include-eol-distros || rosdep update --include-eol-distros) \
 && rosdep install --rosdistro noetic --from-paths /ws/src/deps /tmp/erp42 --ignore-src -r -y \
      --skip-keys="python3-sklearn python3-torch python3-torchvision" \
 && echo '--- rosdep check (remaining unresolved keys, if any) ---' \
 && (rosdep check --rosdistro noetic --from-paths /ws/src/deps /tmp/erp42 --ignore-src || true) \
 && rm -rf /tmp/erp42 /tmp/third_party /var/lib/apt/lists/*

# ---- workspace conveniences -------------------------------------------------------------------------
RUN mkdir -p /ws/logs /ws/src/erp42 \
 && echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc \
 && echo '[ -f /ws/devel/setup.bash ] && source /ws/devel/setup.bash' >> /root/.bashrc \
 && echo 'export ROS_HOME=/ws/logs/ros_home' >> /root/.bashrc \
 && echo 'cd /ws' >> /root/.bashrc
COPY docker/entrypoint.sh /ws/entrypoint.sh
RUN chmod +x /ws/entrypoint.sh
WORKDIR /ws
ENTRYPOINT ["/ws/entrypoint.sh"]
CMD ["bash"]
