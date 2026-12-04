# dz_shadow — 황색 시작 시점 앞차 정지·통과 "단계적 판단" 섀도 모드 (ROS 1 Noetic)

ERP42가 사람이 모는 앞차를 약 2 s 간격으로 따라가는 동안, 가상 SPaT의 황색 시작(t0)부터 0.5 s마다
앞차의 통과 확률을 계산해 **로그로만** 남긴다. 제어 명령(`/ctrl_cmd`, `/ERP42_*` 명령)은 어떤 노드도 발행하지 않는다.
기존 스택(`adaptive_clustering`, `v2x_signal_simulator`, `erp42_planner_cits`)은 수정하지 않고 구독만 한다.

```
/hesai/pandar ─► adaptive_clustering_oa_with_solo ─► /object_info ─┐
/odom/filtered, /ublox/navpvt, /ERP42_velocity ────────────────────┼─► leader_tracker.py ─► /dz/leader (LeaderState, 10 Hz)
                                                                   │                              │
spat_dz_trigger.py ─► /dz/trigger ─► spat_sim_dz.py ─► /v2x_data (Spat_new) ─────────────────────┼─► dz_decider.py ─► /dz/decision (JSON)
        ▲                                   │                                                     │        └─► trials.csv, timeseries.csv
   /dz/leader (auto) / 키 입력 (manual)      └─► dz_signal_web.py  http://<노트북>:8080 (태블릿, 큰 원)   │
                                                                                      rosbag record ◄──────┘
```

## 0. 모델 파일 (config/)

논문 저장소 `../dilemma-zone-prediction/export/`에서 복사(2026-10-29, sha256은 `config/SHA256SUMS`).

| 파일 | 내용 |
|---|---|
| `t50_params.yaml` | d/v 단변량 로지스틱: b0 = 4.880410, b1 = −1.825221 → **t50 = −b0/b1 = 2.6739 s** |
| `mlp_dva_t{0.0,0.5,1.0,1.5,2.0}.joblib` | sklearn `Pipeline(StandardScaler, MLPClassifier(32,16))`, 입력 `[d, v, a]`, `predict_proba[:,1] = P(통과)` |
| `mlp_dva.yaml` | 위 모델 메타데이터. **export 환경: scikit-learn 1.9.1, Python 3.12.3** |
| `mlp_dva_weights.json` | 위 5개 모델의 가중치를 꺼낸 것(`scripts/export_mlp_weights.py`). sklearn 없이 numpy로만 추론하는 예비 경로 |

점검: `python3 scripts/check_models.py --backend both` → `RESULT: OK` 이어야 한다.
`dz_decider.py`는 시작할 때 같은 검사를 하고, 파일이 없거나 **sklearn 버전이 1.9.1과 다르면 에러로 멈춘다**
(`~sklearn_version_policy:=warn`으로 경고만, 또는 `~model_backend:=numpy`로 가중치 JSON 사용).

> ROS Noetic 기본 Python 3.8에는 scikit-learn 1.9.x를 설치할 수 없다(1.7부터 Python ≥ 3.10).
> 현장 노트북이 Python 3.8이면 (a) Python ≥ 3.10 venv에 `scikit-learn==1.9.1`과 rospy를 넣어 `dz_decider.py`만 그 venv로
> 돌리거나, (b) `model_backend:=numpy`를 쓴다(sklearn 1.9.1 환경에서 검증: 최대 오차 1.4e-17).

## 1. 현장 절차 체크리스트

### 1-1. 사전(차고)
- [ ] `catkin_make` 후 `rosmsg show dz_shadow/LeaderState` 가 나오는지, `rospack find dz_shadow`
- [ ] `python3 scripts/check_models.py --backend both` → OK, 출력된 sklearn 버전 메모
- [ ] `pip3 install flask` (없으면 http.server 대체로 동작은 함)
- [ ] 벤치 테스트: `roslaunch dz_shadow dz_shadow_fake.launch` (가짜 센서, 앞차가 황색에 제동)
      → 터미널에 `=== YELLOW`, `Stage 1`, `t+0.5s MLP`, `>>> COMMIT STOP`, `<<< ACTUAL STOP` 순서가 찍히고
      `/ws/logs/fake/<시각>/trials.csv`에 한 행이 생기면 정상(`correct=1`).
      통과 시나리오: `decel:=0 t_yellow:=8.6` (황색 시점 d/v ≈ 1.7 s) → `>>> COMMIT GO`(t+1.0 s 전후), `<<< ACTUAL GO`, `correct=1`.
      `decel:=0`만 주면 황색이 d/v ≈ 4.1 s(t50 2.67 s보다 상류)에서 켜져 모델이 정지로 예측한다
      → `COMMIT STOP`(fallback) / `ACTUAL GO`, `correct=0`. 고장이 아니라 그 거리에서의 모델 예측이다.
- [ ] 차량 치수 측정 → launch 인자: `gps_to_front_m`(GNSS 안테나→앞 범퍼), `lidar_to_front_m`(LiDAR 원점→앞 범퍼),
      `leader_length_m`(앞차 길이: 뒤면 중심→앞 범퍼; 승용차 약 4.5), `lateral_offset_m`
- [ ] 태블릿을 노트북과 같은 Wi-Fi(핫스팟)에 두고 `http://<노트북 IP>:8080` 북마크

### 1-2. 정지선 UTM 찍기
스크립트로 찍기(구독만 함, 결과는 `<log_dir>/stopline.yaml`): 앞 범퍼를 정지선에 맞춰 정차 → `rosrun dz_shadow mark_stopline.py point`
(5 s 평균, 10 cm 넘게 흔들리면 저장 거부, RTK FIX가 아니면 경고) → 20–30 m 상류에서 실행 후 정지선 쪽으로 직진
`rosrun dz_shadow mark_stopline.py heading`(10 m 주행 궤적의 heading, navpvt 값과 비교) → `rosrun dz_shadow mark_stopline.py show`가
launch 인자를 출력한다. 손으로 찍는 방법은 아래.
1. RTK FIX 상태에서 **앞 범퍼를 정지선에 맞춰** 정차, `rostopic echo -n1 /odom/filtered/pose/pose/position` → x, y 기록.
   (`/odom/filtered`는 gps_umd `utm_odometry_node`의 UTM 좌표, 안테나 위치. 앞 범퍼 기준으로 쓰려면 `gps_to_front_m`을 0으로
   두고 여기서 찍은 값을 그대로 쓰거나, 안테나 위치에서 찍고 `gps_to_front_m`을 넣는다. 둘 중 하나만.)
2. 접근 방향 heading: 정지선 20–30 m 상류에서 정지선 방향으로 서서 `rostopic echo -n1 /ublox/navpvt/heading`
   → **+180** 한 값(패치된 ublox 노드가 heading−180을 발행)을 `stopline_heading_deg`에 넣는다. 또는 두 점의 UTM으로
   `atan2(dx_east, dy_north)`. 정지선 heading을 주면 자차 heading 없이도 d_ego가 안정적이다(정차 시 GNSS heading 불안정).
3. 대안: `erp42_planner_cits.py`처럼 경로 파일의 웨이포인트 인덱스로 지정 — `stopline_wp_index:=497 path_file:=24_kcity_bon.txt`
   (정지선 = 그 웨이포인트 UTM, 접근 heading = 5점 전→해당점 방향).

### 1-3. 런치 순서
```bash
# 1) 센서·측위 (기존과 동일)
roslaunch ublox_gps ublox_device.launch
roslaunch gps_common fix_translator.launch          # /ublox/fix -> /odom/filtered
roslaunch hesai_lidar hesai_lidar.launch timestamp_type:=realtime   # 필수: 아래 설명
roslaunch erp42_control_ob erp42_main.launch        # ERP42_status.py(/ERP42_velocity) — 플래너는 수동 모드로 두거나 끈다

# 2) dz_shadow (클러스터링·시뮬레이터·트리거·웹·rosbag 포함)
roslaunch dz_shadow dz_shadow.launch \
  stopline_utm_x:=<x> stopline_utm_y:=<y> stopline_heading_deg:=<deg> \
  intersection_id:=200 signal_group:=1 mode:=auto \
  gps_to_front_m:=0.0 lidar_to_front_m:=0.0 leader_length_m:=4.5 session_name:=day1_run1

# 3) 모니터 (조수석)
rostopic echo /dz/decision          # JSON: yellow / onset / stage / commit / label / end / status(1 Hz)
rostopic echo /dz/leader_debug      # id, valid, d, v, a, g, d_ego
```
- **`timestamp_type:=realtime` 필수**: 기본값이면 `/hesai/pandar`(→ `/object_info` → `/dz/leader`)의 stamp가 LiDAR 내부 시계
  (동기 안 된 센서는 2020년)로 찍혀 `dz_decider`가 황색 시각(ROS 시계)과 맞추지 못한다. `rostopic delay /hesai/pandar`가 0.1–0.2 s면 정상.
- `clustering:=dz`(기본): 기존 `adaptive_clustering_oa_with_solo` 실행파일을 **그대로** 장거리 ROI 인자로 띄운다
  (`clustering_roi:="-0.4 65 -4 4 -0.6 0.3 0 180 1"`). 기존 `adaptive_clustering_oa.launch`는 ROI가 x ≤ 5.5 m라 2 s 간격의
  앞차가 보이지 않는다. 그대로 include하려면 `clustering:=include`, 다른 터미널에서 띄우면 `clustering:=none`.
  LiDAR 높이에 따라 z 범위(−0.6 ~ 0.3)를 조정한다. 클러스터링 영역 분할은 2+3×6+2+3×5 ≈ 35 m 까지라 그 이상은 클러스터가
  안 잡힐 수 있다 → `max_range_m`도 35 전후면 충분(2 s 간격·10 m/s → 20 m).
- `mode:=manual`: 조수석에서 `rostopic pub /dz/trigger std_msgs/Empty "{}" -1`, 또는 별도 터미널에서
  `rosrun dz_shadow spat_dz_trigger.py _mode:=manual` 후 `y` + Enter. (roslaunch 안에서는 stdin이 없어 키 입력이 안 된다.)
- `mode:=free`: 트리거 없이 녹 15–40 s(무작위)·황 4 s·적 10 s 반복.
- `use_sim:=false`: 기존 `v2x_signal_simulator`나 실제 OBU(`/v2x_data`, Spat_new)를 그대로 쓴다(트리거 불가, 판단·로그만).

### 1-4. trial 시작·종료
- **시작**: 해당 신호그룹이 `permissive-clearance`(황색)로 **바뀌는 순간** = t0. 직전 상태가 있어야 한다(첫 수신이 황색이면 무시,
  `~trigger_on_first_yellow`).
  - auto: 시뮬레이터는 녹색을 무작위 15–40 s 유지한 뒤 "armed"(`/dz/sim_status`). 그 뒤 앞차 d/v가 2.5–5.5 s 띠에 들어오면
    띠 안의 무작위 지점에서 황색. 한 접근에 한 번만 트리거되고, 앞차가 다시 띠 상류(d/v > 5.5)로 가거나 3 s 이상 안 보이면 재장전.
    황색 목표 시점을 띠 안에서 뽑은 뒤 d/v가 샘플 사이에 목표와 띠 하한을 함께 건너뛰면 그 자리에서 바로 켠다(`in_band = 0`으로 기록).
    자차가 정지선에서 멀어지는 동안(1 s에 0.3 m 초과: 후진·복귀)은 앞차를 무시한다 — 복귀 중 가짜 trial 방지.
  - manual: `/dz/trigger`(Empty) 수신 시 황색(armed 상태의 녹색일 때만 수락, 아니면 로그로 거부 이유 출력).
- **진행**: t0에 Stage 1 `P0 = sigmoid(b0 + b1·d/v)`와 `P_mlp0 = MLP_0.0(d,v,a)`; t0+0.5/1.0/1.5/2.0 s에 각 시점 모델.
  `P ≥ 0.95 → GO`, `P ≤ 0.05 → STOP` 확정(θ = 0.05), 그 시점에 앞차가 이미 정지선을 넘었으면(d ≤ 0) GO 확정,
  2.0 s까지 미확정이면 마지막 P ≥ 0.5로 확정(`commit_reason = fallback`).
- **실제 라벨**(논문 `label_event`와 동일): 황색 후 앞차 `d < 0` → go, 정지선 앞(d > 0)에서 `v_L < 1.0 m/s` → stop.
  적색 후 3 s 넘어 통과 → `late_go`(논문에서는 미확정으로 제외).
- **종료**: 확정 + 라벨이 모두 나오면 `resolved`, 아니면 **적색 시작 + 6 s**(`red+6s`), 앞차 2 s 이상 소실(`leader_lost`),
  30 s 타임아웃. 종료 시 CSV 한 행 + 시계열 기록. 다음 황색은 종료 3 s 이후만 수락.
- 실험 종료: `Ctrl-C` (진행 중 trial은 `shutdown`으로 닫고 기록). rosbag은 `--lz4`, `/hesai/pandar` 포함이라 분당 수백 MB.

### 1-5. 로그 위치
`<log_dir>/<session_name 또는 YYYYmmdd_HHMMSS>/` — launch 기본 `log_dir`은 `/ws/logs`(docker/ 컨테이너, 호스트 `docker/logs/`); 컨테이너 밖에서는 `log_dir:=$HOME/dz_shadow_logs`처럼 지정
- `trials.csv` : trial마다 한 행 — `trial_id, t0_iso, t0_ros, d0, v0, a0, g0, v_ego0, tt0(d/v), P0, P_mlp0, P_0.5..P_2.0,
  d/v/a_0.5..2.0, commit_time, commit_result, commit_reason, commit_P, d_commit, v_commit, g_commit, v_ego_commit,
  actual_label, t_outcome, d_outcome, v_outcome, time_to_outcome_after_commit(확정→앞차 정지/통과까지 시간),
  dist_to_outcome_after_commit(확정 시점 d − 정지/통과 시점 d), correct, g_min, yellow_s, t_red, end_time, end_reason, n_samples, n_invalid, theta, in_band`
- `timeseries.csv` : 0.1 s 행(t0 − 2 s 프리롤 포함) — `t_rel, d, v, v_raw, a, a_raw, g, lat, d_ego, v_ego, valid, observed, signal_state, stage, P_stage, committed, decision, label`
- `session.yaml` : 노드 파라미터, 모델 파일 sha256, sklearn/python 버전, t50
- `<log_dir>/dz_shadow_<시각>.bag`(세션 폴더가 아니라 `log_dir` 바로 아래, 실측 약 0.4 GB/분) : `/object_info /odom/filtered /ublox/navpvt /ERP42_velocity /v2x_data /dz/* /hesai/pandar /adaptive_clustering/markers` (`-a` 아님)

### 1-6. 좌표·단위 메모 (코드가 가정하는 것)
- `/object_info` (`vehicle_msgs/ObjectInfo`): LiDAR 프레임(`PandarXT-16`) 클러스터 중심 `centerX`(전방 +), `centerY`(좌 +), m, LiDAR 주기 10 Hz.
  `lengthX`는 **y 폭**, `lengthY`는 **z 높이**(이름과 다름). 구독자가 있을 때만 발행된다.
  센서 장착 방향이 다르면 `lidar_forward_axis:=y`, `lidar_left_sign`로 바꾼다.
- `/ERP42_velocity` (`control_msgs/Velocity`): ERP42 피드백 원값(km/h × 10) → `ego_speed_scale = 1/36`으로 m/s. 1 s 이상 끊기면 GNSS 속도로 대체.
  `ERP42_status.py`의 `Speed_Conv`가 하위 바이트 bit 7을 부호로 취급해 **원값 128–255(12.8–25.5 km/h)에서 음수**가 나온다
  → `leader_tracker`는 절댓값을 쓴다(`~ego_speed_abs`, 기본 true). 부호가 없으므로 후진 중에도 양수다.
- `/ublox/navpvt.heading`: 패치된 ublox 노드가 `headMot(deg) − 180`을 **int32**로 발행 → `navpvt_heading_offset_deg = 180`을 더해 진북 기준 heading.
  odom 궤적에서 구한 heading과 90° 이상 다르면 경고(`check ~navpvt_heading_offset_deg`)를 찍는다.
  패치된 노드는 NavPVT의 **heading 외 필드를 모두 0으로** 발행한다(fixType·flags 포함) → RTK 상태는 `/ublox/fix`의 `status`(2 = FIX)로 본다.
  2026-12-04 실차에서 이 heading(+180)은 궤적 heading과 80–150° 달랐다 → `stopline_heading_deg`를 반드시 주고 ego heading에 의존하지 않는다.
- 거리 정의: `d_ego` = 자차 앞 범퍼→정지선(접근 heading 방향 투영), `g` = 자차 앞 범퍼→앞차 클러스터 중심,
  **`d = d_ego − g − leader_length_m`** (앞차 앞 범퍼→정지선). `v_L = v_ego + dg/dt`(중앙 차분), `a_L` = v의 중앙 차분 + 0.3 s 이동평균
  (`a_raw`, `v_raw`도 기록). 발행 샘플은 최신 LiDAR 프레임보다 0.2 s 뒤 시각을 가리킨다(`header.stamp`).

## 2. 실험 후 분석 — 논문 저장소 `scripts/`로 넘기기

`trials.csv`의 `P_mlp0, P_0.5, P_1.0, P_1.5, P_2.0`가 논문의 `results/v2xseq/leadtime_dz/preds_lead*.csv`(폴드 밖 P(go))에
대응하고, `d_0.5..d_2.0 ≤ 0`이 `staged_dz.py`의 `crossed`, `actual_label`(go/stop만; `late_go`·`unresolved`·`lost`는 제외)이 라벨이다.
현장 CSV는 논문 스크립트의 이벤트 테이블 형식(`events_through.csv` 등)이 아니므로 **재생 단계만** 가져다 쓴다:
`dilemma-zone-prediction/` 에서 `scripts/staged_dz.py`의 `decide(P, X, theta)`에 `P = trials[['P_mlp0','P_0.5',...]].values`,
`X = trials[['d0','d_0.5',...]].values <= 0`을 넣으면 θ별 확정 시점·판단이 다시 계산되고, `bench_eval`의 macro-F1/부트스트랩으로
`actual_label`과 비교한다(trial 수가 적으니 CI는 참고용). 시계열은 `timeseries.csv`를 `trial_id`로 묶어 `staged_dz_figure.py`
스타일 그림(d/v, P 단계, 확정 시점)을 그리면 된다. 실차 `a` 잡음 수준(`a_raw` 표준편차)은 FINDINGS의 잡음 민감도 절과 비교할 값이다.
결과 CSV 두 개와 `session.yaml`을 논문 저장소 `data/raw/erp42_shadow/<session>/`(gitignore 영역)에 두고 분석 스크립트를 추가한다.

## 3. 테스트
- `python3 -m pytest dz_shadow/test/test_core.py -v` : ROS 없이 20개 (황색 트리거→P0, 2.0 s 후퇴 확정, 조기 STOP·실제 stop 라벨,
  통과 확정, 적색+6 s 종료, 합성 `/object_info`에서 앞차 선택·ID 유지(0.5 s 갭)·v/a 추정, 정지선 기하, 신호 시퀀서·띠 트리거).
  실제 joblib 모델 테스트는 sklearn 1.9.1이 아닐 때 skip.
- `rostest dz_shadow dz_shadow_fake.test` : 가짜 센서 → leader_tracker → dz_decider 통합(roscore 필요, Noetic 환경에서 실행).
