# docker/ — ROS 1 Noetic 컨테이너에서 ERP42 스택 + dz_shadow 실행

이 노트북(Ubuntu 24.04, ROS 2 Jazzy)에는 Noetic이 없으므로 `osrf/ros:noetic-desktop-full` 기반 컨테이너 안에서
catkin 워크스페이스를 빌드·실행한다. 저장소는 컨테이너에 **bind mount**되므로 호스트에서 편집한 코드가 바로 반영된다.

| 호스트 | 컨테이너 | 비고 |
|---|---|---|
| `<repo>/` | `/ws/src/erp42` | 이 저장소 (RW) |
| 이미지 내 | `/ws/src/deps` | `third_party/dependencies.rosinstall`의 고정 커밋 + 패치 적용 (ublox, gps_umd, Hesai, morai_msgs, rtcm_msgs, usb_cam) |
| `<repo>/docker/logs/` (`LOGS=` 로 변경) | `/ws/logs` | dz_shadow CSV·rosbag·`ROS_HOME`(roslaunch 로그) |
| named volume `erp_noetic_build/devel` | `/ws/build`, `/ws/devel` | 재실행 시 증분 빌드 |

scikit-learn은 설치하지 않는다(모델이 1.9.1로 export, Python 3.8 빌드 없음). `dz_shadow`는 `model_backend:=numpy`
(launch 기본값)로 `config/mlp_dva_weights.json`을 쓴다.

## 1. 빌드·실행 순서

```bash
# 0) 호스트에 docker가 있고 사용자가 docker 그룹에 있어야 함 (sudo 없이 docker ps 가 되면 OK)
docker/build.sh                 # 이미지 erp42_noetic:latest (처음 10~20분: desktop-full + apt + 서드파티 clone; buildx 없으면 legacy builder 자동)
xhost +local:docker             # rviz/rqt 를 쓸 때 한 번 (X11 허용)

docker/run.sh                   # 컨테이너 erp_noetic 시작 -> /ws 에서 catkin_make -> bash
#   BUILD=0 docker/run.sh       # catkin_make 생략
#   LOGS=/data/dz_logs docker/run.sh
docker/exec.sh                  # 두 번째/세 번째 터미널 (ROS·devel 자동 source)
docker/exec.sh "roslaunch dz_shadow dz_shadow_fake.launch"   # 한 줄 실행도 가능
```

컨테이너 안(`/ws`)에서 수동 빌드: `catkin_make -j$(nproc) -DCMAKE_BUILD_TYPE=Release && source devel/setup.bash`.
한 패키지만: `catkin_make --only-pkg-with-deps dz_shadow` (끝나면 `catkin_make -DCATKIN_WHITELIST_PACKAGES=""`로 해제).

### dz_shadow 확인 (센서 없이)
```bash
# 터미널 1
docker/run.sh
# 터미널 2
docker/exec.sh
roslaunch dz_shadow dz_shadow_fake.launch          # 가짜 센서: 앞차가 황색에 3 m/s^2 제동 -> COMMIT STOP / ACTUAL STOP
ls /ws/logs/fake/*/trials.csv                        # 호스트: docker/logs/fake/<시각>/trials.csv
rostest dz_shadow dz_shadow_fake.test                # 통합 테스트 (약 30 s)
python3 -m pytest /ws/src/erp42/dz_shadow/test/test_core.py -q   # 순수 파이썬 단위테스트 (sklearn 테스트는 skip)
```

### 실차
```bash
# 터미널 1: 센서
docker/exec.sh "roslaunch ublox_gps ublox_device.launch"
docker/exec.sh "roslaunch gps_common fix_translator.launch"       # /ublox/fix -> /odom/filtered
docker/exec.sh "roslaunch hesai_lidar hesai_lidar.launch timestamp_type:=realtime"   # realtime 필수 (dz_shadow/README_dz.md 1-3)
docker/exec.sh "roslaunch erp42_control_ob erp42_main.launch"      # ERP42_status(/ERP42_velocity); 플래너는 수동 모드
# 터미널 2: dz_shadow (클러스터링·시뮬레이터·트리거·웹·rosbag)
docker/exec.sh "roslaunch dz_shadow dz_shadow.launch stopline_utm_x:=... stopline_utm_y:=... stopline_heading_deg:=... mode:=auto session_name:=day1"
```
`--net=host`라 컨테이너의 `:8080`(운전자 웹페이지)·`11311`(roscore)이 호스트 포트 그대로다. 태블릿은 `http://<노트북 IP>:8080`.

## 2. LiDAR 이더넷 (Hesai PandarXT-16)

- 저장소 launch의 LiDAR 주소: `hesai_lidar.launch`(패치본) 기본 **`server_ip 192.168.1.201`, `lidar_recv_port 2368`, `gps_port 10110`**,
  `ma_rrt_path_plan/launch/lidar_all.launch`도 같은 인자를 쓴다. 센서가 다른 IP면 `roslaunch hesai_lidar hesai_lidar.launch server_ip:=...`.
- 호스트 NIC에 LiDAR 대역 고정 IP(센서가 192.168.1.201이면 호스트는 192.168.1.100 등). `--net=host`이므로 컨테이너는 호스트 NIC를 그대로 쓴다.
  ```bash
  ip link                                            # 유선 NIC 이름 확인 (enp3s0 등)
  # NetworkManager (Ubuntu 데스크톱)
  nmcli con add type ethernet ifname enp3s0 con-name lidar ipv4.method manual ipv4.addresses 192.168.1.100/24
  nmcli con up lidar
  # 임시(재부팅 시 사라짐)
  sudo ip addr add 192.168.1.100/24 dev enp3s0 && sudo ip link set enp3s0 up
  ping 192.168.1.201                                 # LiDAR 응답 확인
  sudo tcpdump -i enp3s0 udp port 2368 -c 3          # 포인트 패킷 들어오는지
  ```
- 컨테이너에서 `rostopic hz /hesai/pandar` 가 10 Hz 전후면 정상. 안 나오면: 호스트 방화벽(`sudo ufw status`), 동일 대역 IP 충돌,
  LiDAR 쪽 목적지 IP 설정(웹 UI `http://192.168.1.201`에서 Destination IP = 호스트 IP 또는 브로드캐스트).

## 3. GPS(u-blox ZED-F9P)·ERP42 시리얼

- 저장소 설정: ublox 패치 `zed_f9p.yaml` → **`device: /dev/ttyUSB1`, 115200**; ERP42 시리얼 `ERP42_status.py` → **`/dev/ttyUSB0`**, 115200.
  (RTK 보정은 OBU/RTCM 경로에 따라 별도.)
- 포트 확인(호스트): `ls -l /dev/ttyACM* /dev/ttyUSB*`, `dmesg | tail` 또는 `udevadm info -q property -n /dev/ttyUSB0 | grep ID_`.
  ZED-F9P를 USB로 직결하면 보통 `/dev/ttyACM0`로 뜬다 → `rosparam`/yaml의 `device`를 맞춘다
  (`roslaunch ublox_gps ublox_device.launch` 는 패치된 yaml을 고정으로 읽으므로 `/ws/src/deps/ublox/ublox_gps/config/zed_f9p.yaml` 수정).
- 권한: 컨테이너는 `--privileged -v /dev:/dev`라 root로 바로 열린다. 호스트에서 직접 쓸 때는 `sudo usermod -aG dialout $USER` 후 재로그인.
- USB 허브 순서로 ttyUSB 번호가 바뀌면 udev 규칙으로 고정: `/etc/udev/rules.d/99-erp42.rules`에
  `SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="erp42"` 식으로 추가 (VID/PID는 `lsusb`).

## 4. rviz / rqt (GUI)

```bash
xhost +local:docker            # 호스트에서 한 번 (세션마다)
docker/run.sh                  # DISPLAY 와 /tmp/.X11-unix 를 자동 전달
docker/exec.sh rviz            # 또는 rqt_graph, rqt_plot
```
`run.sh`는 `nvidia-container-toolkit`이 있으면 `--gpus all`을 붙인다. rviz가 "could not connect to display"면 `echo $DISPLAY`가 비었는지,
`xhost`를 했는지 확인. Wayland 세션이면 `xhost +local:docker`가 Xwayland에 적용되며 보통 동작한다.

## 5. 자주 나는 문제

| 증상 | 원인 / 해결 |
|---|---|
| `docker: permission denied` | `sudo usermod -aG docker $USER` 후 재로그인 |
| `apt-get update` 실패 (키 만료) | 베이스 이미지는 `snapshots.ros.org/noetic/final` 고정 스냅숏을 쓴다. 그래도 실패하면 `docker/build.sh --no-cache` |
| `rosdep update` 가 noetic을 건너뜀 | Noetic은 EOL이라 `--include-eol-distros` 필요 (Dockerfile에 포함) |
| 첫 `catkin_make`에서 `hesai_lidar/PandarScan.h`, `gps_common/GPSFix.h`, `vehicle_msgs/Track.h`, `adaptive_clustering/ClusterArray.h` No such file | 업스트림 CMake가 메시지 헤더 생성 의존성을 안 걸어 병렬 빌드 순서 문제. `run.sh`의 엔트리포인트가 `-k` 1차 빌드 후 2차 빌드를 자동으로 돌린다(1차 로그 `/ws/logs/catkin_make.pass1.log`). 수동이면 `catkin_make`를 한 번 더 |
| `morai_msgs` clone 실패 (이미지 빌드) | 원 저장소 `morai-developergroup/morai_msgs`가 GitHub에서 사라짐(404). Dockerfile이 같은 커밋이 있는 `MORAI-Autonomous/MORAI-ROS_morai_msgs`로 바꿔 받는다 (`third_party/dependencies.rosinstall`도 같은 식으로 고치는 것을 권함) |
| catkin_make 중 `control_msgs` 충돌 경고 | `msgs/control_msgs`가 `/opt/ros`의 동명 패키지를 overlay — 정상. 워크스페이스 버전(`Velocity.msg`)이 우선 |
| `ModuleNotFoundError: dz_shadow` | `source /ws/devel/setup.bash` 안 됨 → `docker/exec.sh`로 들어오거나 수동 source |
| dz_decider가 sklearn 버전 에러로 종료 | `model_backend:=numpy`(기본) 확인. sklearn 백엔드는 1.9.1이 필요하고 Python 3.8에는 없다 |
| `/object_info` 가 안 나옴 | 구독자가 있을 때만 발행됨(leader_tracker가 구독하면 나옴). 클러스터링 ROI·z 범위(`clustering_roi`) 확인 |
| 로그 폴더 권한 | 컨테이너가 root로 쓰므로 `docker/logs/` 파일이 root 소유 → `sudo chown -R $USER docker/logs` |
| `roscore` 두 개 | `--net=host`라 호스트의 ROS 2 데몬과는 무관하지만, 호스트에 Noetic roscore가 있으면 11311 충돌 |
| 시간/타임존 | 컨테이너는 UTC. CSV `t0_iso`는 컨테이너 로컬시각 → 필요하면 `run.sh`에 `-e TZ=Asia/Seoul -v /etc/localtime:/etc/localtime:ro` 추가 |
| torch 필요한 노드(lane_detector, delivery) | 이미지에 torch 미포함. `pip3 install torch torchvision --index-url https://download.pytorch.org/whl/cpu` (CPU) |
