# Rescue UGV Project

LIMO Pro에서 먼저 검증한 뒤 Husky로 확장하는 재난 대응 추종·복귀 로봇 프로젝트입니다.

## 외부 코드 및 원본 출처

본 프로젝트에는 LIMO Pro 구동 및 실습을 위해  
WeGo Robotics에서 제공한 LIMO Pro ROS2 예제 코드를 포함하고 있습니다.

- 원본 제작자: WeGo Robotics
- 원본 저장소: [WeGo-Robotics/limo_pro](https://github.com/WeGo-Robotics/limo_pro)
- 가져온 날짜: 2026-07-21
- 사용 목적: LIMO Pro 구동, 센서 연동 및 졸업작품 개발 참고
- 수정 사항: 졸업작품 기능에 맞게 일부 코드를 수정하거나 추가할 예정입니다.

원본 코드의 저작권과 라이선스는 각 원본 제작자 및 패키지의 라이선스를 따릅니다.

## 1단계: LIMO Pro 차체만 움직여 보기

기준 코드는 [WEGO Robotics의 `limo_pro`](https://github.com/WeGo-Robotics/limo_pro)이며, 현재 프로젝트는 검증한 커밋을 `limo_pro.repos`에 고정합니다. 저장소의 차체 드라이버는 ROS 2 Humble 구성을 사용하고 `/cmd_vel`(`geometry_msgs/msg/Twist`)을 입력으로 받습니다.

### 안전 준비

- 처음에는 LIMO의 바퀴가 바닥에 닿지 않도록 받침대 위에 올립니다.
- 주변 사람과 물건을 치우고 비상 정지 수단을 손에 둡니다.
- 리모컨/앱의 주행 모드와 실제 장착 휠 모드가 일치하는지 확인합니다.
- 다른 navigation, 추종, teleop 노드는 모두 종료합니다. `/cmd_vel` 발행자는 한 개만 둡니다.

### 워크스페이스 만들기

LIMO Pro 본체의 Ubuntu 터미널에서 실행합니다.

```bash
mkdir -p ~/rescue_ugv_ws/src
cd ~/rescue_ugv_ws/src
git clone https://github.com/jino12492/rescue-ugv-project.git
vcs import . < rescue-ugv-project/limo_pro.repos
```

`vcs`가 없다면 먼저 설치합니다.

```bash
sudo apt update
sudo apt install python3-vcstool python3-rosdep
```

필요한 패키지만 의존성을 설치하고 빌드합니다.

```bash
cd ~/rescue_ugv_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to limo_base
source install/setup.bash
```

### 1. 연결 상태 확인

```bash
cd ~/rescue_ugv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
bash src/rescue-ugv-project/scripts/limo_preflight.sh
```

기본 시리얼 장치 이름은 `ttylimo`입니다. 검사에서 장치를 찾지 못하면 다음 명령으로 실제 이름을 확인합니다.

```bash
ls -l /dev/ttylimo /dev/ttyUSB* 2>/dev/null
```

### 2. 차체 드라이버 실행

터미널 1:

```bash
cd ~/rescue_ugv_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch limo_base limo_base.launch.py port_name:=ttylimo
```

터미널 2에서 노드와 토픽을 확인합니다.

```bash
source /opt/ros/humble/setup.bash
source ~/rescue_ugv_ws/install/setup.bash
ros2 node list
ros2 topic info /cmd_vel
ros2 topic echo /odom --once
```

`/cmd_vel`의 Subscriber count가 1 이상이어야 합니다. 현재 WEGO 차체 드라이버 소스는 namespace와 관계없이 `/cmd_vel`, `/odom`, `/imu`, `/limo_status`를 절대 토픽 이름으로 사용합니다.

### 3. 키보드로 아주 천천히 움직이기

바퀴를 띄운 상태에서 터미널 2에 실행합니다.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel
```

화면 안내에 따라 속도를 충분히 낮춘 다음 짧게 전진/후진을 확인합니다. 키 입력을 놓으면 정지 명령이 전송되며, 종료는 `Ctrl+C`입니다. 종료 후에도 바퀴가 움직이면 즉시 차체 드라이버를 종료하고 전원을 차단합니다.

`teleop_twist_keyboard`가 없다면 설치합니다.

```bash
sudo apt install ros-humble-teleop-twist-keyboard
```

## 현재 확인된 기본 예제

- 차체 드라이버: `ros2 launch limo_base limo_base.launch.py`
- 키보드 주행: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`
- WEGO 전체 센서 bringup: `ros2 launch wego teleop_launch.py`
- 단순 `/cmd_vel` 발행 예제: `limo_ros2_application` 패키지의 `move_limo`

처음 시험에서는 센서 전체 bringup이나 `move_limo` 예제를 사용하지 않습니다. `move_limo`는 정현파 속도를 계속 발행하므로 동작 범위가 직관적이지 않습니다. 차체 드라이버와 키보드 조작만 실행하는 편이 초기 하드웨어 확인에 적합합니다.

## 다음 확인 항목

차체 주행이 확인되면 LiDAR, RGB-D 카메라, EKF를 각각 독립적으로 실행하고 토픽과 TF를 검증합니다. 그 뒤에만 사람 추종 노드가 `/cmd_vel`을 발행하도록 연결합니다.

---

# 바닥 지형 인지 파이프라인 (capstone_terrain)

바닥용 RGB-D → 높이 지도 → 기하학적 위험도 파이프라인이다. 위의 차체 구동
안내와 별개이며, **구동 명령(`/cmd_vel`)을 발행하지 않는다.**

```
Depth Image + CameraInfo  (또는 기존 PointCloud2)
  → REP-118 단위 검증 + 유효성 필터
  → 측정 시각 기준 TF 변환
  → rolling 로컬 높이 지도 (odom 계열 frame)
  → 경사 / 거칠기 / 단차 / 미관측 분석
  → OccupancyGrid + RViz + 진단
```

카메라·로봇이 하나도 연결되어 있지 않아도 입력부터 지도 출력까지 전부
실행·검증할 수 있다.

## 패키지

| 패키지 | 종류 | 역할 |
|---|---|---|
| `capstone_terrain` | ament_cmake (C++17 + Eigen) | 투영·높이 지도·지형 분석·장착 TF·합성 장면 생성 |
| `capstone_bringup` | ament_cmake | launch, RViz, 합성 통합 테스트 |
| `capstone_people` | ament_python | 선택 실행 사람 인지 모듈 (기본 **비활성**) |

기존 `src/limo_ros2`(WeGo 벤더 코드)와 `src/limo_capstone`은 수정하지 않았다.

## 빌드

이 노트북의 활성 환경은 **ROS 2 Jazzy**다 (`/opt/ros/humble`은 손상된 잔재이니
사용하지 말 것 — `docs/environment_report.md` 참고).

```bash
cd /home/a/UGV/rescue-ugv-project
source /opt/ros/jazzy/setup.bash
colcon build --packages-select capstone_terrain capstone_bringup capstone_people --symlink-install
source install/setup.bash
```

## 실행 — 장비 없이 합성 데모

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash

# RViz까지 함께 (scene: flat | ramp | step_up | drop_off | post | occluded)
ros2 launch capstone_bringup synthetic_demo.launch.py scene:=step_up rviz:=true

# mm 단위(uint16) 입력으로 동일 장면
ros2 launch capstone_bringup synthetic_demo.launch.py scene:=ramp depth_encoding:=16UC1

# PointCloud2 입력 경로로 실행 (Astra의 /camera/depth/points 와 같은 경로)
ros2 launch capstone_bringup synthetic_demo.launch.py \
    scene:=step_up input_mode:=pointcloud publish_pointcloud:=true

# 노이즈 + Depth 구멍
ros2 launch capstone_bringup synthetic_demo.launch.py \
    scene:=flat depth_noise_std_m:=0.005 hole_fraction:=0.3 rviz:=true
```

다른 터미널에서 출력 확인:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 topic echo /terrain/diagnostics --once
ros2 topic hz /terrain/traversability
```

RViz에서 `ElevationCloud`의 **Channel Name**을 `slope_deg` / `roughness_m` /
`step_m` / `age_sec` / `z`로 바꾸면 레이어를 전환할 수 있다.

## 감지 한계 (합성 입력 실측)

추측이 아니라 `characterize.py`로 sweep해서 얻은 값이다. 전체 표는
`docs/detection_limits.md`.

| 대상 | 한계 |
|---|---|
| 올라가는 단차 | **≥ 4 cm** CAUTION, **≥ 5 cm** BLOCKED (셀 0.05 m 기준) |
| 경사 | 0~35°에서 **±1.4° 이내** |
| 좁은 기둥 | **폭 2 cm까지** 검출 |
| 내려가는 단차 | 높이 정확, **UNKNOWN 띠로 표현**(BLOCKED 아님) |
| Depth 노이즈 | **σ ≤ 5 mm**에서 오탐 없음 |

⚠️ **`max_step_m: 0.040`은 "4 cm 단차를 막는다"는 뜻이 아니다.** 실제로 BLOCKED가
되는 건 약 5 cm부터다. 셀이 단차 경계를 걸쳐 평균이 나기 때문에 측정된
`step_m`은 실제의 절반 수준이다. 작은 턱이 중요하면 `map.resolution: 0.025`로
낮춰라 (2 cm까지 CAUTION, CPU +25 %, 10 Hz 유지).

```bash
ros2 run capstone_bringup characterize.py --sweep step
ros2 run capstone_bringup characterize.py --sweep all --csv limits.csv
```

## 성능 — 빌드 플래그부터 확인할 것

`CMAKE_BUILD_TYPE`이 비어 있으면 colcon은 **최적화 플래그를 전혀 붙이지 않는다.**
Eigen이 무거워서 그 차이가 결정적이다 (640×400, 전체 픽셀):

| 빌드 | 지도 갱신율 | CPU |
|---|---|---|
| `-O0` (플래그 없음) | **2.04 Hz** | **101 %** |
| `-O3` (Release) | **10.00 Hz** | **14.3 %** |

`capstone_terrain`은 이제 빌드 타입이 비어 있으면 자동으로 Release가 된다.
로봇에서 빌드한 뒤 한 번 확인해라:

```bash
grep -m1 CXX_FLAGS build/capstone_terrain/CMakeFiles/terrain_mapper.dir/flags.make
# -O3 -DNDEBUG 가 보여야 한다
```

최적화 빌드에서 640×400 @ 10 Hz 기준: `depth_subsample: 2`(기본)에서 CPU 5.5 %,
전체 픽셀(`1`)에서도 14.3 %. 드롭 0.

**로봇에서 직접 재라.** 카메라 없이 한 줄이면 된다:

```bash
ros2 run capstone_bringup mapper_benchmark.py --sweep-subsample
```

목표 Hz를 지키는 가장 조밀한 `depth_subsample`을 알려준다.

## 테스트

```bash
# 단위 테스트 (C++ gtest + Python)
source /opt/ros/jazzy/setup.bash
colcon test --packages-select capstone_terrain capstone_people
colcon test-result --verbose

# 합성 end-to-end 통합 테스트 (약 13분, 실제 노드를 띄운다)
source install/setup.bash
ROS_DOMAIN_ID=77 ros2 run capstone_bringup synthetic_integration_test.py

# 한 케이스만
ROS_DOMAIN_ID=77 ros2 run capstone_bringup synthetic_integration_test.py --only step_up
ROS_DOMAIN_ID=77 ros2 run capstone_bringup synthetic_integration_test.py --list
```

LIMO 배포 대상(22.04/Humble) 호환성 확인:

```bash
scripts/humble_container.sh build
scripts/humble_container.sh test
```

## 실행 모드

| 모드 | launch | 상태 |
|---|---|---|
| `synthetic_demo` | `capstone_bringup/synthetic_demo.launch.py` | **실행·검증 완료** |
| `bag_replay` | `capstone_bringup/bag_replay.launch.py` | 작성 완료, bag 없어 **실행 미검증** |
| `live_topics` | `capstone_bringup/live_topics.launch.py` | 작성 완료, 센서 없어 **실행 미검증** |
| `limo_onboard` | `capstone_bringup/limo_onboard.launch.py` | 이번에 **실행하지 않음**. device config에 `UNKNOWN_SET_ME`가 남아 있으면 스스로 실행을 거부한다 |
| `limo_astra_terrain` | `capstone_bringup/limo_astra_terrain.launch.py` | 실제 Astra 카메라용. 작성 완료, 카메라 없어 **실행 미검증** |
| `synthetic_dual_demo` | `capstone_bringup/synthetic_dual_demo.launch.py` | 카메라 2대 합성 융합. **검증 완료** |
| `camera_view` | `capstone_bringup/camera_view.launch.py` | RGB/Depth 영상만 확인. Depth 경로는 합성 입력으로 **검증 완료**, RGB는 미검증 |
| `full_system` | `capstone_bringup/full_system.launch.py` | 바닥 파이프라인 + 선택적 사람 모듈 한 번에. `source:=synthetic\|astra\|live` |

## 카메라 2대 구성 (바닥용 + 사람용)

| 역할 | 높이 | 방향 | 바닥 관측 구간(최소거리 0.6m 가정) |
|---|---|---|---|
| floor | 0.20 m | 아래 30° | 0.57 ~ 1.57 m |
| person | 0.30 m | 정면 0° | 0.72 ~ 3.99 m |

둘 다 RGB-D이고 **하나의 높이 지도에 융합**된다. 겹치는 0.72~1.57m 구간이
상호 캘리브레이션의 신호원이다. 전체 절차는 `docs/dual_camera_setup.md`.

```bash
# 합성 2대 데모 (장비 불필요)
ros2 launch capstone_bringup synthetic_dual_demo.launch.py rviz:=true

# 장착 오차를 주입해서 지도에 어떻게 나타나는지 보기
ros2 launch capstone_bringup synthetic_dual_demo.launch.py person_z_error_m:=0.06
ros2 launch capstone_bringup synthetic_dual_demo.launch.py person_pitch_error_deg:=2.0

# 평평한 바닥을 기준 타깃으로 장착 오차 실측
ros2 run capstone_bringup dual_camera_calib_check.py --reference-frame base_footprint
```

⚠️ **base_link는 지면이 아니다.** 저장소 URDF를 실제로 띄워 확인한 결과
`base_footprint → base_link`는 **z = +0.150 m**다. 바닥→렌즈 높이를 그대로
`body_translation_z`에 넣으면 **15 cm 오차**가 난다. 올바른 값은
floor `0.050`, person `0.150`.

⚠️ **벤더 `multi_dabai.launch.py`를 그대로 쓰지 마라.** 남의 시리얼 번호가
하드코딩돼 있고, 카메라 간 TF가 전부 0인 더미라 두 카메라가 같은 지점에
겹쳐진다. 자세한 내용과 대처는 `docs/dual_camera_setup.md`.

## 사람 3D 위치 (RGB-D)

사람용이 RGB-D이므로 2D LiDAR 융합 없이 depth에서 직접 3D 위치가 나온다.

```bash
ros2 launch capstone_people person_detection.launch.py \
    enable_person_detection:=true enable_person_range:=true
```

출력 `/perception/person/detections_3d` (`vision_msgs/Detection3DArray`).
bbox 중앙 패치의 median을 쓰고, 배경이 섞이면 거절한다. 못 잰 사람에게
거리를 지어내지 않는다. 검출기 가중치가 없으므로 `range_validated`는 `False`다.

## 카메라 영상만 보기 (RGB + Depth)

지형 지도와 무관하게 "카메라가 제대로 나오나"만 볼 때 쓴다.

```bash
# 드라이버를 이미 띄운 상태에서
ros2 launch capstone_bringup camera_view.launch.py

# 드라이버까지 함께
ros2 launch capstone_bringup camera_view.launch.py start_camera:=true
```

`rviz/cameras.rviz`에 RGB 영상, Depth 영상, IR 영상(기본 off), Depth 점군,
색입힌 점군, TF가 들어 있다. **모든 카메라 토픽의 Reliability가 Best Effort로
설정되어 있다** — 이걸 Reliable로 두면 Astra 드라이버와 매칭이 안 돼서
패널이 그냥 빈 채로 남는다(토픽 이름 문제로 착각하기 쉬움).

영상만 빠르게 보려면 RViz 없이도 된다:

```bash
ros2 run rqt_image_view rqt_image_view
```

## 실제 LIMO Pro 카메라로 지형 확인하기

절차 전체는 `docs/limo_camera_bringup.md`에 있다. 요약:

```bash
# 0) 카메라를 달기 전에: 이 장착각으로 바닥이 실제로 보이는지 계산
ros2 run capstone_bringup limo_camera_check.py --geometry

# 1) 카메라만 독립 실행 (차체 bringup 하지 말 것)
ros2 launch astra_camera dabai.launch.py

# 2) 읽기 전용 사전 점검 - 토픽/QoS/encoding/CameraInfo/TF
ros2 run capstone_bringup limo_camera_check.py

# 3) 지형 지도
ros2 launch capstone_bringup limo_astra_terrain.launch.py rviz:=true
```

⚠️ **0단계를 건너뛰지 마라.** 렌즈 높이 0.20 m에 아래 30°면, Astra급의 흔한
최소 측정거리(0.6 m) 기준으로 **화면 중앙이 보는 바닥(0.40 m)이 센서
최소거리보다 가깝다.** 실제 측정 가능 구간은 약 0.57 ~ 1.57 m 앞뿐이고
바로 앞은 UNKNOWN으로 남는다. 코드 문제가 아니라 기하학적으로 예정된
결과이며, 도구가 이를 `FAIL`로 알려준다.

벤더 드라이버(`/home/a/UGV/src/ros2_astra_camera`) 소스에서 확인된 값:
Depth `16UC1`(**밀리미터**), `/camera/depth/image_raw`,
`/camera/depth/camera_info`, **둘 다 BEST_EFFORT**, `depth_align: true`(기본),
`publish_tf: False`(기본). 설정은
`capstone_terrain/config/device_limo_astra.yaml`.

## 사람 인지 모듈 (선택)

기본적으로 꺼져 있으며, 카메라나 가중치가 없어도 바닥 파이프라인을 막지 않는다.

```bash
ros2 launch capstone_people person_detection.launch.py                     # DISABLED 상태로 대기
ros2 launch capstone_people person_detection.launch.py enable_person_detection:=true

# 바닥 파이프라인과 함께
ros2 launch capstone_bringup full_system.launch.py enable_person_detection:=true
```

현재 백엔드는 `null`이며 상태는 `DETECTOR_NOT_VALIDATED`다. 빈 검출 결과는
"사람이 없다"가 아니라 **"추론을 하지 않았다"**는 뜻이다.

## 설정 파일

| 파일 | 범위 |
|---|---|
| `capstone_terrain/config/terrain_algorithm.yaml` | 모든 실행 모드 공통 알고리즘 |
| `capstone_terrain/config/device_synthetic.yaml` | 합성 데모 전용 **가정값** |
| `capstone_terrain/config/device_limo.yaml` | LIMO Pro 일반 템플릿 — `UNKNOWN_SET_ME` 미실측 |
| `capstone_terrain/config/device_limo_astra.yaml` | 벤더 Astra 드라이버 기준 1대 설정 |
| `capstone_terrain/config/device_synthetic_dual.yaml` | 합성 2대 |
| `capstone_terrain/config/device_limo_dual.yaml` | LIMO 2대 일반 템플릿 |
| `capstone_terrain/config/device_limo_dual_astra.yaml` | LIMO 2대, 벤더 `camera1`/`camera2` 이름 기준 |

## 안전 경계 (반드시 읽을 것)

- 현재 임계값(경사 20°, 단차 0.04 m 등)은 **합성 테스트용**이며 LIMO Pro의
  실제 주행 한계가 아니다.
- `GEOMETRICALLY_CLEAR`는 기하학적 조건 통과만 뜻한다. 마찰·연약지반·투명체·
  젖은 바닥의 안전을 보장하지 않는다.
- Depth가 없는 곳은 **UNKNOWN**이다. 구덩이도, 안전한 평지도 아니다.
- footprint 미실측 상태이므로 출력은 셀 단위 기하 결과이지 footprint를 고려한
  통과 가능 판정이 아니다.
- 이번 구현은 모터 제어에 연결되어 있지 않다.

## 문서

| 문서 | 내용 |
|---|---|
| `docs/environment_report.md` | 확인된 환경, ROS 선택 근거, FastDEM 시도 결과, UNKNOWN 목록 |
| `docs/interfaces.md` | 토픽·메시지·필드·상태값 정의와 단위/좌표계 계약 |
| `docs/test_results.md` | 실행한 테스트와 실측 수치, SKIPPED 항목 |
| `docs/dual_camera_setup.md` | **카메라 2대 구성과 캘리브레이션 절차** |
| `docs/detection_limits.md` | **무엇을 감지할 수 있고 없는지 — 실측 특성화** |
| `docs/limo_camera_bringup.md` | 실제 카메라로 지형 지도 만드는 절차와 장착 기하 경고 |
| `docs/limo_deployment.md` | 나중의 LIMO 이식 절차와 실측 체크리스트 |
