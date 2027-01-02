# scripts/ - Rover에서 편하게 사용하기 위한 도우미 스크립트

## 주요 파일

| 파일 | 용도 |
|------|------|
| `download_code.sh` | Google Drive `5.Code` 다운로드 및 `src/` 설치 |
| `run_docker.sh` | Docker 컨테이너 실행 스크립트 (워크스페이스 마운트 포함) |
| `setup_rover.sh` | 로버(Jetson Orin)에서 처음 한 번 실행할 셋업 스크립트 |
| `update_code.sh` | git pull + 필요한 동기화 (로버에서 주로 사용) |

## 사용 순서 (로버에서)

### 1. 처음 설정 (한 번만)

```bash
cd /home/jetson
git clone https://github.com/abraxas4/ROSMASTER-R2-fork.git
cd ROSMASTER-R2-fork
chmod +x scripts/*.sh
bash scripts/setup_rover.sh
```

### 2. 코드 업데이트할 때 (이게 핵심!)

```bash
cd /home/jetson/ROSMASTER-R2-fork
bash scripts/update_code.sh
```

이 스크립트는:
- `git pull` 실행
- 필요시 workspace 권한 정리
- (선택) 컨테이너 재시작 안내

### 3. Docker 실행

```bash
bash scripts/run_docker.sh
```

컨테이너 안에서:

```bash
cd /root/yahboomcar_ros2_ws
source install/setup.bash
# 또는 colcon build 후 사용
```

## PC에서 작업하는 경우

1. 이 repo를 clone
2. ROS2 코드 최초 설치:
   ```bash
   bash scripts/download_code.sh
   # 또는 브라우저로 받은 zip:
   bash scripts/download_code.sh --from-zip ~/Downloads/ROSMASTER-R2-ROS2-Code.zip
   ```
3. `code/yahboomcar_ros2_ws/src/` 아래 패키지 수정
4. git add/commit/push
5. 로버에서 위 `update_code.sh` 실행

## 주의
- `run_docker.sh` 는 기존 로버 스크립트를 기반으로 수정한 예시입니다.
- USB 장치 경로(/dev/...) 는 실제 연결된 장치에 따라 수정하세요.
- Orin 모델에 따라 user 이름이 `jetson` 또는 `orin` 일 수 있습니다. 필요시 경로를 수정하세요.

## 저장된 맵에서 RViz 클릭 주행

자동 순찰 없이, 저장된 Cartographer 맵(yaml/pgm) + AMCL + Nav2만 띄우고 RViz에서 Nav2 Goal(기본 사용)이나 waypoint를 찍어 이동합니다.

```bash
bash scripts/start_saved_map_nav.sh --rviz
# 필요하면 맵 원점에 초기 자세를 넣을 때: --publish-initial-pose
# 맵 지정: bash scripts/start_saved_map_nav.sh --rviz /path/to/map.yaml
# 중지: Ctrl-C 또는 bash scripts/stop_robot_stack.sh
```

- 기본 맵은 `~/maps/registry.json`의 active 항목, 없으면 `~/maps/cartographer/20261130_091200.yaml`
- Nav2 파라미터는 `scripts/params/r2_nav_saved_map.yaml` (`r2_nav.yaml` 복사, 여유 간격 약 5 cm)
- `geofence_patrol.py`와 `patrol_waypoint_generator`는 시작하지 않음. RViz에서 Nav2 Goal / waypoint를 찍으면 로봇이 움직임. 녹화가 시작되는 것은 초기 위치를 찍고 Nav2가 켜진 뒤임(`[3/4] 녹화 시작`)
- 주행 전에 `record_mapping_bag.sh`로 녹화가 시작된 것을 확인함

### 표준화 스위치 (2026-12-08, 기본값 = 표준 구성 + nvblox)

기본값: `STD_CMD=1 CONTROLLER=mppi USE_CAMERA=1 CAMERA_LAYER=nvblox DRIVER=ros2_control`. 12-08 이전 스택은 `STD_CMD=0 CONTROLLER=rpp USE_CAMERA=0 DRIVER=python`.

```bash
STD_CMD=1 bash scripts/start_saved_map_nav.sh --rviz                       # twist_mux + collision_monitor
STD_CMD=1 CONTROLLER=mppi USE_CAMERA=1 bash scripts/start_saved_map_nav.sh --rviz
DRIVER=ros2_control bash scripts/start_saved_map_nav.sh --rviz             # yahboom_r2_hardware (STM32 펌웨어 그대로)
CAMERA_LAYER=voxel bash scripts/start_saved_map_nav.sh --rviz              # 카메라 층을 VoxelLayer(CPU)로 (기본은 nvblox, GPU)
```

- `CAMERA_LAYER=nvblox` (기본): nvblox_node(GPU)가 깊이 영상으로 3D 지도를 만들고, 단면 `/nvblox_node/static_map_slice`(5 Hz (200 ms))를 로컬 코스트맵의 nvblox_layer에 넣음. 로컬 = obstacle_layer(라이다) + nvblox_layer + inflation_layer. 글로벌 코스트맵은 라이다만.
- nvblox 상태 감시: `nvblox_health_log.py` (읽기 전용). 로그 `~/r2_exports/nav_logs/nvblox_health_<시각>.log`. 첫 (칸이 있는) slice 전에는 `STARTING`. 깊이 영상 < 5 Hz (200 ms), TF 나이 > 0.5초, slice 1.0초 이상 끊김이면 `WARN`.
- DDS(UDP) 수신 버퍼 4 MB: `sudo cp scripts/system/60-r2-dds-rmem.conf /etc/sysctl.d/ && sudo sysctl --system` (로봇에는 2027-01-01 설치됨).
- 조이스틱: L1(buttons[6])을 누르고 있는 동안만 수동 조작. L2(buttons[8])는 속도 기어 0.25/0.50/0.75/1.0 순환(다음 시작 때 적용).

### 정지 순서 (2027-01-02)

`bash scripts/stop_robot_stack.sh`, 운용 앱의 정지, 시작 스크립트의 Ctrl-C 모두 같은 순서입니다.

1. `ros2_control_node`에 SIGINT를 먼저 보내고 끝날 때까지 최대 2초 기다림
2. 드라이버 `yahboom_r2_hardware`가 꺼지면서 STM32에 모터 정지 명령을 보냄
3. 시리얼이 풀리면 정지 스크립트가 모터 정지 명령을 한 번 더 보냄(예비, 정지 호출 뒤 2.0초 안이 기준)
4. Cartographer가 돌고 있으면 맵 저장 → Nav2, nvblox, 카메라, 녹화 등 종료
5. 시작 스크립트의 Ctrl-C는 정지를 먼저 하고, 녹화 파일이 닫히기를 기다리는 것은 그 뒤

- 설명·시험 순서: `docs/R2_방향.html`
- 런타임 워크스페이스에 Python 노드 반영: `bash scripts/deploy_runtime_python.sh --dry-run` → 확인 후 옵션 없이
- 실행마다 `~/r2_exports/nav_logs/flags_<시각>.txt` (스위치, 달라진 파라미터, /cmd_vel 발행자 수)

## 맵 녹화와 PC 반출

맵을 만들며 돌아다닐 때 카메라·라이다·명령 속도를 같이 남기는 스크립트임. 모터를 움직이지도, Nav2 목표를 보내지도 않음.

### `record_mapping_bag.sh`

```bash
bash scripts/record_mapping_bag.sh
# 중지: Ctrl-C
```

- 기본 저장 위치: `/data/bags/mapping_YYYYMMDD_HHMMSS` (`BAG_ROOT` 로 바꿀 수 있음)
- 여유 공간이 5 GB 미만이면 녹화를 거부함
- 가능하면 mcap, 아니면 sqlite3. 1분마다 파일을 나누고(`--max-bag-duration 60`), 닫힌 파일만 zstd 로 압축함
- 기록 토픽: `/scan`, `/tf`, `/tf_static`, `/odom`, `/ackermann_steering_controller/odometry`, `/imu/data_raw`, `/cmd_vel`, `/battery_voltage`, `/map`, `camera_info`, Nav2 진단(`/plan`, `/local_plan`, `/local_costmap/costmap`, `/global_costmap/costmap`, 명령 단계 `/cmd_vel_nav` 등), 깊이 점군 `/camera/depth/points_rec`(기본 2 Hz (500 ms), `RECORD_CLOUD_HZ`로 바꿈, 0이면 기록 안 함)
- 카메라 원본 영상(`/camera/color/image_raw`, `/camera/depth/image_raw`)은 기록하지 않음(2026-12-11). 압축 영상은 있을 때만 기록함
- 카메라 토픽이 지금 없으면 경고만 하고, 켜지면 이어서 기록함
- `/scan` 과 카메라 토픽은 BEST_EFFORT 이라 `scripts/params/record_mapping_bag_qos.yaml` 로 맞춰 둠. 기본값(RELIABLE)이면 라이다가 0건이 됨
- 백그라운드로 띄웠을 때는 Ctrl-C 대신 `kill -TERM <pid>` (상태 파일 `/data/bags/.recording`)
- 녹화 중 상태 파일은 `/data/bags/.recording`

### `offload_bags.sh`

자동으로 시작하지 않음. 필요할 때 직접 실행함.

```bash
OFFLOAD_HOST=<PC주소> OFFLOAD_USER=user OFFLOAD_DIR=C:/Users/user/r2_bags \
  bash scripts/offload_bags.sh
```

- 완료된 분할 파일만 보냄. 지금 녹화 중인 파일과, 녹화 중인 디렉터리의 `metadata.yaml` 은 건드리지 않음
- 전송 뒤 양쪽에서 크기와 sha256 을 비교하고, 둘 다 같을 때만 R2 원본을 지움
