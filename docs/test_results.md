# 테스트 결과 — 2026-09-08

이 문서는 **실제로 실행한 것만** 기록한다. 실행하지 않은 항목은 `SKIPPED`이며
PASS에 포함하지 않는다. 다음 네 가지는 서로 다른 상태다.

```
단위 테스트 PASS  ≠  ROS 통합 PASS  ≠  실센서 PASS  ≠  로봇 아키텍처 빌드 PASS
```

현재 상태: 앞의 두 개는 PASS, 뒤의 두 개는 **미실행(SKIPPED)** 이다.

---

## 1. 단위 테스트 (C++ gtest + Python pytest)

### 1.1 Ubuntu 24.04 / ROS 2 Jazzy (노트북 호스트) — **PASS**

```bash
cd /home/a/UGV/rescue-ugv-project
source /opt/ros/jazzy/setup.bash
colcon build --packages-select capstone_terrain capstone_bringup capstone_people --symlink-install
colcon test --packages-select capstone_terrain capstone_people
colcon test-result --verbose
```

```
capstone_terrain : 35 tests, 0 errors, 0 failures, 0 skipped
capstone_people  : 17 tests, 0 errors, 0 failures, 0 skipped
```

(colcon 집계에는 gtest 개별 케이스와 ctest 항목이 함께 잡힌다. 바이너리별
실제 gtest 케이스 수는 아래 표와 같고 합계는 31개다.)

gtest 바이너리별 내역:

| 테스트 바이너리 | 결과 |
|---|---|
| `test_camera_mount` | 8 tests, PASSED |
| `test_depth_projection` | 6 tests, PASSED |
| `test_elevation_map` | 6 tests, PASSED |
| `test_traversability` | 11 tests, PASSED |
| `capstone_people` (pytest + lint) | 17 tests, PASSED (검출기 백엔드 4, 사람 거리 추정 10, lint 3) |

핵심 수치 검증:

- **20cm / 아래 30° 변환**: 광학좌표 `(0, 0, 0.40)` → 지면 테스트 좌표
  `(0.34641016151377546, 0, 0)`, 허용오차 `1e-9`. 무노이즈 순수 산술이므로
  기준을 엄격하게 잡았고, 실행 후 완화하지 않았다.
- **중심 시선 지면 교차 거리**: `0.34641016 m` (= 0.20 / tan 30°).
- **각도 부호 회귀 방지**: `DownIsPositivePitchAboutBodyY` — REP-103 body
  frame에서 "아래 30°"는 pitch **+30°** 이며 −30°가 아님을 잠근다.
- **단위 등가성**: 동일 장면의 `16UC1`(mm) 입력과 `32FC1`(m) 입력이
  점 좌표 기준 `1e-4 m` 이내에서 일치. 1 mm 양자화가 유일한 차이다.
  `× 0.001`을 두 번 곱하는 사고를 잡는다.
- **경사면 오분류 방지**: 15° 경사로에서 추정 경사 `15.0 ± 0.05°`,
  roughness 임계를 넘지 않음(= "거친 바닥"으로 분류되지 않음).

추가된 핵심 검증:

- **LIMO base_link 높이**: 저장소의 `limo_description` URDF를 xacro로 전개하고
  `robot_state_publisher`를 실제로 띄워 TF를 읽었다.
  `base_footprint -> base_link = (0, 0, 0.150)`.
  따라서 바닥→렌즈 0.20 m 카메라의 `body_translation_z`는 **0.050 m**이며,
  0.20을 그대로 쓰면 **15 cm 오차**가 난다.
  `LimoBaseLinkOriginIsNotOnTheGround`가 이 관계를 잠근다.
- **스톡 URDF 카메라는 우리 장착이 아니다**: URDF의 `depth_camera_link`는
  지면 0.45 m, 내림각 0°다. `StockLimoUrdfCameraIsNotThisProjectsMount`가
  이를 명시적으로 구분한다.
- **사람 3D 위치 추정** (`test_person_range.py`, 10개): 광축 투영, mm/m 등가성,
  0/NaN/Inf 무효 처리, 배경 혼입 거절(`AMBIGUOUS_DEPTH`), median의 아웃라이어
  내성, 유효거리 게이트, 박스가 화면 밖인 경우.

### 1.1.1 lint 적용 범위 (정직하게)

| 패키지 | lint | 상태 |
|---|---|---|
| `capstone_people` | `ament_flake8` + `ament_pep257` + `ament_copyright` **강제** | 0 issues |
| `capstone_terrain` (C++) | 컴파일러 `-Wall -Wextra -Wpedantic` | 경고 0 |
| `capstone_terrain` / `capstone_bringup`의 Python **도구·테스트 스크립트** | **미적용** | flake8 기준 49건 (따옴표 스타일 Q000, docstring 마침표 D400/D401, import 순서 I100/I101) |

도구·테스트 스크립트에는 lint를 걸지 않았다. 전부 스타일 항목이고 동작에는
영향이 없다. 다만 **"lint 통과"라고 주장하지 않기 위해** 여기에 적어 둔다.
나중에 켜려면 `capstone_bringup`에 `ament_lint_auto`를 추가하고 위 항목들을
정리하면 된다.

### 1.2 Ubuntu 22.04 / ROS 2 Humble 컨테이너 — **PASS**

```bash
scripts/humble_container.sh build
scripts/humble_container.sh test
```

```
Summary: 3 packages finished     # capstone_terrain, capstone_bringup, capstone_people
Summary: 52 tests, 0 errors, 0 failures, 0 skipped
```

**이 실행에서 실제 이식 버그를 하나 잡았다.** 첫 시도에서 Humble(GCC 11)
빌드가 실패했다:

```
traversability.hpp:91:3: error: 'size_t' does not name a type
elevation_map.cpp:65:17: error: 'index' was not declared in this scope
```

`<cstddef>`를 명시적으로 include하지 않아 GCC 13(Jazzy)에서는 간접 include로
통과했지만 GCC 11에서는 실패했다. 세 헤더에 `#include <cstddef>`를 추가해
해결했고, 이후 Humble/Jazzy 양쪽에서 통과한다.

두 번째로 잡은 것은 lint 차이다. Humble의 `ament_pep257`은 `D213`
(여러 줄 docstring 요약은 둘째 줄에서 시작)을 강제하는데 Jazzy는 그렇지 않아,
Jazzy에서 통과하던 새 모듈이 Humble에서만 실패했다. 스타일을 맞춰 해결했다.

**경계**: 이 컨테이너는 **x86_64**다. 이 PASS는 **ROS 2 Humble API 호환성만**
증명한다. LIMO Pro의 CPU 아키텍처는 arm64(aarch64, Jetson Orin Nano)로
확인되었지만, arm64 대상 빌드는 이번 세션에서 수행되지 않았고 여전히
검증되지 않았다.

---

## 2. ROS 통합 테스트 (합성 입력, 장비 없음) — **30/30 PASS**

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=77
ros2 run capstone_bringup synthetic_integration_test.py
```

각 케이스는 실제 노드를 띄우고, 합성 입력이 **실제 투영·TF·지도·분석 코드를
통과한 결과**에 대해 단언한다. 미리 만든 정답 지도를 발행하는 경로는 없다.

```
PASS     flat_float32            10.2s
PASS     flat_uint16             10.1s
PASS     unit_equivalence         0.0s
PASS     ramp                    10.2s
PASS     step_up                 10.2s
PASS     drop_off                10.2s
PASS     post                    10.2s
PASS     occluded                10.2s
PASS     depth_holes             10.2s
PASS     noise                   10.2s
PASS     pointcloud_flat         10.1s
PASS     pointcloud_step_up      10.2s
PASS     depth_pointcloud_agreement   0.0s
PASS     accumulate_moving_flat  14.2s
PASS     accumulate_moving_step  14.2s
PASS     bag_replay              28.9s
PASS     live_topics             16.6s
PASS     bag_loop_reset          60.3s
PASS     person_module_isolation  11.2s
PASS     person_interface        12.4s
PASS     person_range_interface  14.5s
PASS     dual_camera_fusion      24.3s
PASS     dual_camera_extrinsic_error  24.3s
PASS     dual_camera_calib_tool  83.0s
PASS     dual_camera_no_false_time_reset  14.2s
PASS     dual_camera_one_dies    23.4s
PASS     launch_override_takes_effect  12.1s
PASS     no_tf                    6.5s
PASS     expiry                  16.3s
PASS     no_motion_publisher      7.1s
total 891.3s, 0 failure(s)
```
(exit code 0)

### 2.1 입력 경로와 지형 판정

| 케이스 | 무엇을 잡는가 |
|---|---|
| `flat_float32` / `flat_uint16` | 평지에서 CLEAR > 50셀, BLOCKED = 0, 최대 경사 < 3°, 높이 편차 < 0.02 m |
| `unit_equivalence` | mm 입력과 m 입력의 지도가 셀 수 ±10, 평균 높이 5 mm 이내 |
| `ramp` | 15° 경사로에서 최대 경사 > 10°, CAUTION/BLOCKED 발생 |
| `step_up` | 6 cm 턱이 필터·셀 평균으로 사라지지 않고 BLOCKED로 남음 |
| `drop_off` | 내려간 바닥 높이 < −0.05 m 보존 + 가장자리 뒤 UNKNOWN 띠 ≥ 10셀 |
| `post` | 12 cm 좁은 기둥이 살아남음 |
| `occluded` | 가림 뒤가 안전한 평지로 채워지지 않음 (UNKNOWN ≥ 20셀) |
| `depth_holes` | Depth 50% 무효 시 BLOCKED = 0, 구멍이 낭떠러지로 둔갑하지 않음 |
| `noise` | 5 mm 노이즈에서도 CLEAR 셀 유지 |
| `pointcloud_flat` | `input_mode=pointcloud` 경로 동작, CameraInfo를 요구하지 않음, 드롭 0 |
| `pointcloud_step_up` | 점군 경로에서도 6 cm 턱이 BLOCKED로 검출됨 |
| `depth_pointcloud_agreement` | 두 입력 경로가 같은 바닥에 대해 평균 높이 5 mm 이내로 일치 |

### 2.2 실행 모드

| 케이스 | 무엇을 잡는가 |
|---|---|
| `bag_replay` | 합성 장면을 **실제로 rosbag2에 녹화**한 뒤 `--clock`으로 재생, `use_sim_time`으로 지도 생성 확인 |
| `bag_loop_reset` | `--loop` 재생으로 시각이 역행할 때 `time_resets > 0`, 평지를 두 번 재생해도 BLOCKED 생성 안 됨 |
| `live_topics` | 센서 토픽이 **이미 실행 중**인 상태를 흉내내어 mapper만 붙였을 때 동작 |
| `accumulate_moving_flat` | `accumulate:=true` + 전진 주행. 평지가 평평하게 유지되고(최대 편차 < 0.02 m, 최대 경사 < 3°), 관측 셀이 단일 프레임보다 크게 늘고, **지도 원점이 실제로 로봇을 따라 이동** |
| `accumulate_moving_step` | 여러 자세에서 융합해도 6 cm 턱이 뭉개지지 않고 두 면(0 m, 0.06 m)이 동시에 남음 |

### 2.3 실패 처리와 안전 경계

| 케이스 | 무엇을 잡는가 |
|---|---|
| `no_tf` | TF 없으면 전 셀 UNKNOWN, identity TF로 대체하지 않음, `UNCALIBRATED` 보고 |
| `expiry` | 입력이 끊기면 TTL 후 지도가 전부 UNKNOWN으로 복귀, `input_stale=true` |
| `no_motion_publisher` | ROS graph와 `ros2 node info`에 `/cmd_vel`·`Twist`가 없음 |

### 2.4 카메라 2대 구성

| 케이스 | 무엇을 잡는가 |
|---|---|
| `dual_camera_fusion` | 두 카메라를 하나의 지도에 융합했을 때 관측 셀이 바닥 카메라 단독보다 **엄격히 많아짐**. 2대일 때 프레임별 지도 삭제가 자동으로 꺼지는지(`single_frame_clear=false`) 확인 |
| `dual_camera_extrinsic_error` | 사람 카메라의 장착값에 **6 cm 측정 오차**를 주입하면 평평한 바닥에 CAUTION/BLOCKED가 생기고 최대 단차가 2 cm 이상 커짐. 오차 0일 때는 BLOCKED 0 |
| `dual_camera_calib_tool` | 캘리브레이션 도구가 **알려진 주입 오차를 복원**하는지. 아래 2.6 참고 |
| `dual_camera_no_false_time_reset` | 동기화되지 않은 두 카메라의 타임스탬프 지터가 클럭 리셋으로 오탐되지 않음 (`time_resets == 0`) |
| `launch_override_takes_effect` | launch 인자(`min_depth_m:=0.80`)가 실제로 노드에 도달해 유효거리 게이트에 반영되는지. 조용히 무시되는 실패를 잡는다 |
| `dual_camera_one_dies` | 사람 카메라 소스를 **SIGKILL**로 죽였을 때: 죽은 쪽만 `input_stale=true`·비-OK 레벨로 보고되고, 살아남은 카메라는 계속 `OK`, 지도가 전부 UNKNOWN으로 무너지지 않음. 카메라별 진단을 따로 두는 이유가 이것이다 |

### 2.5 사람 모듈 분리

| 케이스 | 무엇을 잡는가 |
|---|---|
| `person_module_isolation` | 사람 모듈을 함께 띄워도 바닥 파이프라인 `last_status=OK`, 턱 검출 유지, `/cmd_vel` 없음 |
| `person_interface` | 합성 RGB 패턴 투입 시 **입력 이미지 header로 stamp된 빈 Detection2DArray**가 프레임마다 발행되고, `detector_validated=false`와 `DETECTOR_NOT_VALIDATED`가 유지됨 |

| `person_range_interface` | RGB-D 사람 카메라의 depth 수신·단위변환·intrinsics 캐시가 실제로 동작하고, 프레임마다 **입력 header로 stamp된 빈** `Detection3DArray`가 나옴. `depth_stale=False`가 depth가 실제로 수신·해석되었다는 증거다 |

`person_interface`와 `person_range_interface`는 **배관만** 검증한다. 합성 색 패턴은 사람이 아니므로
어떤 검출기가 사람을 검출한다는 근거가 될 수 없고, 이 경로에서는 추론이
전혀 실행되지 않는다.

### 2.6 캘리브레이션 도구 검증 (알려진 오차 주입)

합성 2대 장비는 카메라의 **물리적 위치(렌더링용 참 프레임)** 와
**메시지에 stamp되는 믿는 프레임**을 분리할 수 있다. 그래서 장착 *측정* 오차만
정확히 주입할 수 있고, 도구의 출력을 정답과 대조할 수 있다.

| 주입한 오차 | `dual_camera_calib_check.py`가 복원한 값 |
|---|---|
| 없음 | `+0.0000 m`, `pitch 0.000°`, 평면 잔차 RMS `0.00 mm` |
| 높이 `+0.050 m` | `+0.0500 m`, 보정값 `body_z = +0.3000 m` (= 참값) |
| 높이 `+0.060 m` | `+0.0600 m` |
| 각도 `+2.0°` | `pitch −2.000°`, 보정값 `down_angle = 0.000°` (= 참값) |
| 각도 `−1.5°` | `pitch +1.500°` |

두 개의 각도 데이터점으로 부호 규약을 확정했다:
**`fitted_pitch = −(장착각 오차)`**, 즉 `보정값 = 현재값 + fitted_pitch`.
이 규약은 `dual_camera_calib_tool` 케이스가 회귀 검사한다.

이 도구가 구속하는 것은 **높이·pitch·roll뿐**이다. 평면 하나로는 바닥을
따라가는 `x`/`y`와 `yaw`가 구속되지 않는다. **실제 카메라에서는 미검증.**

### 개발 중 잡은 실제 결함

1. **합성 렌더러의 불연속 처리 오류** — 높이 불연속(수직면)에서 선형보간을
   하면 공중에 뜬 점이 생겨 6 cm 턱이 3셀에 걸친 완만한 경사로 렌더링됐다
   (`step_m` 최대 0.0376 m < 임계 0.04 m → BLOCKED 미발생). 이분법(30회)으로
   교체해 실제 카메라처럼 수직면 위의 점이 나오도록 수정했다.
2. **`drop_off` 기대값 오류(테스트 쪽 실수)** — 내려가는 단차의 수직면은 위·뒤에
   있는 카메라에서 **물리적으로 보이지 않는다.** 정답은 "BLOCKED 턱"이 아니라
   "UNKNOWN 가림 띠 + 그 너머 낮아진 높이 보존"이다. 기대값을 물리적으로
   올바른 쪽으로 바꿨고, 결과에 맞춰 임계값을 낮추지 않았다.
3. **launch 인자 문법 오류(테스트 쪽)** — `device_config=...`를 썼는데
   `ros2 launch`는 `name:=value`만 인자로 받는다. 그 결과 `bag_loop_reset`이
   의도한 device config 대신 기본값으로 실행되어 실패했다. `:=`로 수정.
4. **다중 카메라에서 시간 역행 오탐 (실제 버그, 수정 완료)** — 시간 역행을
   **공유** "마지막 스탬프" 하나로 판정하고 있었다. 동기화되지 않은 두 카메라의
   프레임은 서로 끼어들며 도착하므로(실측 1~32 ms 차이), 정상 지터가 클럭
   리셋으로 오탐되어 **초당 여러 번 지도 전체가 지워졌다.** 한 번의 2대 실행
   로그에서 "input time went backwards" 경고가 **75회** 나왔다.
   판정을 **카메라별**로 바꾸고 `time_jump_tolerance_sec`(기본 0.10 s)를
   두었다. 수정 전 바이너리에서 새 회귀 테스트가 실패하고 수정 후 통과하는 것을
   확인했으며, `bag_loop_reset`의 실제 4.16 s 역행 감지는 그대로 동작한다.
5. **합성 생성기의 초기화 순서 버그** — `render_frame` 파라미터를
   `optical_frame`보다 먼저 선언해 `AttributeError`로 죽었다. 명시값을 준
   인스턴스는 `or` 단락평가로 우연히 살아남아 한쪽 카메라만 죽는 형태로
   나타났다.
6. **꺼진 카메라가 대수에 포함되던 문제 (수정 완료)** — `cameras: [floor, person]`로
   선언하고 `person.enabled: false`로 꺼도 "카메라 2대"로 세어서, `accumulate:=false`의
   프레임별 지도 삭제가 되살아나지 않았다. **활성** 카메라 수로 판정하도록 고쳤고
   진단에 `cameras_active`를 노출한다.
7. **`bag_loop_reset` 테스트의 타이밍 취약성 (수정 완료)** — 고정 20초를 기다리다
   보니, 시스템 부하로 재생 시작이 늦어지면 첫 loop이 수집 창 밖으로 밀려 실패했다.
   `time_resets > 0`이 관측될 때까지 기다리는 **조건 대기**로 바꿨다. 실행 시간도
   35초 → 20.8초로 줄었다.
8. **테스트 스위트 자체의 flakiness (수정 완료)** — 앞 케이스가 띄운 노드가 아직
   살아 있는 채로 다음 케이스가 시작되어 `live_topics`,
   `person_module_isolation`, `bag_loop_reset`이 산발적으로 실패했다. 각 케이스
   시작 전에 ROS graph에 이전 노드가 남아 있지 않은지 확인하는 게이트를 넣었다.
9. **최적화 없이 빌드되고 있었다 (실제 버그, 수정 완료 — 영향이 가장 컸다)** —
   `CMAKE_BUILD_TYPE`을 설정하지 않아 colcon이 `-O` 플래그를 하나도 붙이지
   않았다. Eigen 코드가 `-O0`이면 몇 배 느려서, 640×400 전체 픽셀이 **2.04 Hz /
   CPU 101 %** 밖에 안 나왔다. Release 기본값을 넣자 **10.00 Hz / CPU 14.3 %**로
   바뀌었다 (처리량 약 7배, CPU 약 18배). 이 버그를 못 잡았으면 Orin Nano에서는
   확실히 못 돌았을 것이다. 자세한 내용은 3.0절.
10. **params 파일 노드 키 우선순위로 launch 인자가 무시됨 (실제 버그, 수정 완료)** —
   ROS 2는 여러 params 파일에서 **파일 순서보다 노드 키의 구체성**을 우선한다.
   `device_*_dual.yaml`을 `terrain_mapper:` 노드 이름으로 썼더니, `launch_ros`가
   생성하는 `/**:` 오버라이드가 매번 졌다. 결과적으로
   `min_depth_m:=0.8` 같은 launch 인자가 **에러도 경고도 없이 무시**됐고,
   특성화 sweep이 모든 값에서 똑같은 결과를 내면서 드러났다.
   (같은 파일에 없던 `person.enabled`는 정상 적용되어 더 헷갈렸다.)
   mapper 섹션을 `/**:`로 바꾸고, 노드마다 달라야 하는 mount TF 섹션만 노드
   이름으로 남겼다. `launch_override_takes_effect` 케이스가 회귀를 잡는다.
11. **잔여 `/clock` 발행자 (수정 완료)** — 위 게이트가 **우리 노드만** 감시하고
   rosbag2의 `/rosbag2_player`는 보지 않았다. 이전 케이스의 재생기가 남아
   `/clock`을 계속 발행하면, `use_sim_time`으로 도는 다음 케이스의 시간 기준이
   조용히 오염된다. 이 때문에 `bag_loop_reset`이 **단독 실행에서는 통과하고
   전체 스위트에서만 실패**하는 형태로 나타나, 원인이 우리 코드인 것처럼
   보였다. 계측해 본 결과 시간 역행 감지 로직 자체는 정상이었다
   (재생 30초 동안 리셋 11회, 경고 문구도 정확).
   `rosbag2_player`/`rosbag2_recorder`를 감시 대상에 추가하고, bag을 쓰는
   케이스는 시작 전에 **`/clock` 발행자가 0개인지 확인**하도록 했다.

---

## 3. 성능 실측 (노트북, 합성 입력)

### 3.0 ⚠️ 가장 큰 성능 문제는 코드가 아니라 빌드 플래그였다

`CMAKE_BUILD_TYPE`을 설정하지 않으면 colcon은 **최적화 플래그를 하나도 붙이지
않는다**(`-std=gnu++17 -Wall -Wextra -Wpedantic`이 전부). Eigen은 템플릿이
무거워서 `-O0`이면 몇 배가 느려진다. 같은 코드, 같은 입력으로:

| `depth_subsample` | 프레임당 점 | `-O0` (기본) | `-O3` (Release) |
|---|---|---|---|
| 1 | 256,000 | **2.04 Hz, CPU 101 %** | **10.00 Hz, CPU 14.3 %** |
| 2 | 64,000 | 7.37 Hz, CPU 101 % | 10.00 Hz, CPU **5.5 %** |
| 3 | 28,676 | 10.00 Hz, CPU 78.3 % | 10.00 Hz, CPU 3.9 % |
| 4 | 16,000 | 10.00 Hz, CPU 59.6 % | 10.00 Hz, CPU 3.2 % |

**처리량 약 7배, CPU 약 18배 차이다.** `-O0`에서는 640×400 전체 픽셀이 2 Hz밖에
안 나와 쓸 수 없었는데, `-O3`에서는 코어 하나의 14 %로 10 Hz가 나온다.

`capstone_terrain/CMakeLists.txt`가 이제 빌드 타입이 비어 있으면 **Release로
기본 설정**한다. 디버깅할 때만 명시적으로 바꾼다:

```bash
colcon build --packages-select capstone_terrain --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

**로봇에 올릴 때 반드시 확인할 것**: 빌드 로그에 `-O3 -DNDEBUG`가 있는지.
```bash
grep -m1 CXX_FLAGS build/capstone_terrain/CMakeFiles/terrain_mapper.dir/flags.make
```

### 3.1 최적화 빌드에서의 실측 (640×400 @ 10 Hz, 지도 3.0×2.0 m @ 0.05 m)

| `depth_subsample` | 프레임당 점 | 지도 갱신율 | 주기 median | 주기 p95 | CPU | RSS |
|---|---|---|---|---|---|---|
| 1 | 256,000 | 10.00 Hz | 100.1 ms | 107.0 ms | 14.3 % | 38.5 MB |
| **2** (기본) | 64,000 | 10.00 Hz | 100.0 ms | 100.3 ms | **5.5 %** | 36.3 MB |
| 3 | 28,676 | 10.00 Hz | 100.0 ms | 100.4 ms | 3.9 % | 35.8 MB |
| 4 | 16,000 | 10.00 Hz | 100.0 ms | 100.3 ms | 3.2 % | 35.8 MB |

모든 구성에서 프레임 드롭 0. 여유가 크므로 기본값 `depth_subsample: 2`는
실제 카메라의 추가 부하와 카메라 2대 구성을 감안한 보수적인 값이다.

측정에 쓴 도구는 로봇에서도 그대로 돌아간다:

```bash
ros2 run capstone_bringup mapper_benchmark.py --sweep-subsample
```

카메라 없이 합성 평면을 자기 프로세스에서 발행하고 실제 `terrain_mapper`를
붙여 측정한 뒤, 목표 Hz를 지키는 가장 조밀한 `depth_subsample`을 알려준다.
Orin Nano에서 이 명령 한 줄이면 추측 없이 설정값이 나온다.

### 3.2 장시간 안정성 (3분 연속, 최적화 빌드)

640×400 @ 10 Hz, `subsample=2`로 180초 연속 구동:

| 항목 | 값 |
|---|---|
| 지도 갱신율 | 10.00 Hz |
| 주기 median / p95 | 100.0 ms / 102.9 ms |
| CPU | 5.7 % (코어 1개 기준) |
| 피크 RSS | 36.7 MB |
| 프레임 드롭 | 0 |

3분 동안 갱신율이 흔들리지 않고 메모리도 늘지 않았다. (3분은 로봇 운용 시간을
대표하지 않는다. 장시간 검증은 실장비에서 별도로 해야 한다.)

### 3.3 측정 방법에 대한 메모

CPU는 `/proc/<pid>/stat`의 jiffies 증분으로 측정한다. `ps -o pcpu`는 **프로세스
생애 평균**이라 시작 직후에 읽으면 실제보다 낮게 나온다. 또 측정 프로세스가
발행기를 함께 돌리면 서로 CPU를 뺏어 결과가 왜곡되므로, 벤치마크는 발행기를
**별도 프로세스**로 띄운다.

---

## 3.5 실장비 경로에서 코드 검토로 잡은 결함 (2차)

실제 LIMO Pro 카메라 경로를 준비하면서 벤더 드라이버
`/home/a/UGV/src/ros2_astra_camera` 소스를 읽어 확인한 사항이다. **하드웨어 실행이 아니라
소스 근거**이며, 하드웨어 검증은 여전히 미완료다.

1. **CameraInfo QoS 불일치 (치명적, 수정 완료).**
   드라이버는 CameraInfo를 `rclcpp::QoS{1}.best_effort()`로 발행하는데
   (`ob_camera_node.cpp:306`), `terrain_mapper`는 이를 RELIABLE로 구독하고
   있었다. RELIABLE 구독자는 BEST_EFFORT publisher와 **매칭 자체가 되지
   않으므로**, 실장비에서 모든 Depth 프레임이 `NO_CAMERA_INFO`로 버려졌을
   것이다. `camera_info_qos` 파라미터를 추가하고 기본값을 `sensor`
   (BEST_EFFORT)로 바꿨다. BEST_EFFORT 구독자는 BEST_EFFORT/RELIABLE
   publisher 양쪽과 호환되므로 이 방향이 안전하다.
2. **Depth ↔ CameraInfo frame_id 불일치 감지 추가.**
   `depth_align: true`(dabai 기본값)이면 드라이버가 Depth 이미지와 그
   CameraInfo에 **컬러 optical frame**을 찍는다 (`ob_camera_node.cpp:445`).
   raw depth와 RGB-aligned depth를 섞어 쓰는 사고를 잡기 위해 두 frame_id를
   비교해 경고하고, 진단 `depth_camerainfo_frame_match`로 노출한다.
3. **장착 기하가 이 센서와 맞지 않을 수 있음 (미해결, 사용자 실측 필요).**
   `limo_camera_check.py --geometry` 결과: 렌즈 0.20 m / 아래 30° 에서
   화면 중앙이 보는 바닥은 렌즈로부터 **0.400 m**인데, Astra급의 흔히
   인용되는 최소 측정거리는 **0.6 m**다. 즉 중심 시선조차 측정 불가
   구간에 있고, 실제 관측 가능 바닥은 약 **0.57 ~ 1.57 m** 앞뿐이다.
   최소 측정거리 0.6 m는 **가정값**이므로 실제 유닛에서 실측해야 한다.

QoS 변경 후 합성 통합 테스트를 다시 돌려 회귀가 없음을 확인했다
(아래 4절의 재실행 결과 참고).

---

## 3.6 카메라 2대 구성에서 새로 확인된 사실 (소스·URDF 근거)

하드웨어 실행이 아니라 **저장소에 들어 있는 벤더 소스와 URDF를 실제로 빌드·실행해**
확인한 내용이다.

| 항목 | 확인된 값 | 근거 |
|---|---|---|
| `base_footprint -> base_link` | **z = +0.150 m** | `limo_four_diff.xacro` 전개 후 `robot_state_publisher` TF 실측 |
| URDF의 `depth_camera_link` | 지면 0.45 m, 내림각 **0°** | 위와 동일. **우리 장착과 다르다** |
| URDF optical frame 이름 | `depth_link` | 드라이버는 `cameraN_depth_optical_frame` → **TF 경로 없음** |
| `multi_dabai.launch.py` 시리얼 | **남의 장비 시리얼이 하드코딩** | `serial_number1/2` |
| 카메라 간 TF | **전부 0인 더미** | 같은 launch의 `dummy_tf_node` |
| 다중 카메라 토픽 | `/camera1/...`, `/camera2/...` | `duplicate_params()` + namespace |
| 시리얼 확인 방법 | `ros2 run astra_camera list_devices_node` | `list_devices_node.cpp` |

바닥 커버리지 계산 (`limo_camera_check.py --geometry`, 최소거리 0.6 m 가정):

| 카메라 | 바닥 관측 구간 | 근거리 사각지대 |
|---|---|---|
| floor (0.20 m, 30°↓) | 0.57 ~ 1.57 m | **FAIL** — 중심 시선 0.40 m < 0.60 m |
| person (0.30 m, 0°) | 0.72 ~ 3.99 m | OK — 0.776 m ≥ 0.60 m |

겹치는 0.72~1.57 m 구간이 상호 캘리브레이션 신호원이다.

---

## 3.7 저장소 벤더 패키지의 Jazzy 빌드 가능성

기존에 저장소에 들어 있던 패키지들이 개발 호스트(Jazzy)에서 빌드되는지 확인했다.
Humble 대상으로 작성된 코드라 전부 된다는 보장이 없어 실제로 돌려 보았다.

```bash
colcon build --packages-select <pkg> --symlink-install
```

| 패키지 | Jazzy 빌드 | 비고 |
|---|---|---|
| `limo_msgs` | **OK** | |
| `limo_base` | **OK** | 차체 드라이버. 이번 작업에서 **실행하지 않았다** |
| `robot_localization` | **OK** | EKF. 누적 모드에 필요한 odom 공급원 후보 |
| `ydlidar_ros2_driver` | **OK** | |
| `limo_description` | **OK** | TF 실측에 실제로 사용했다 |

빌드가 된다는 것과 **하드웨어에서 동작한다**는 것은 다른 상태다. 위 패키지들은
이번에 빌드만 확인했고 실행·통신은 검증하지 않았다.

---

## 3.8 감지 한계 특성화

`characterize.py`로 장면의 특징 크기를 sweep해 **무엇이 감지되고 무엇이 안
되는지**를 측정했다. 전체 표와 해석은 `docs/detection_limits.md`.

핵심만:

| 대상 | 측정된 한계 |
|---|---|
| 올라가는 단차 | 4 cm CAUTION / 5 cm BLOCKED (셀 0.05 m). `max_step_m: 0.040` 설정값과 다르다 |
| 경사 | 0~35°에서 오차 ±1.4° 이내, 경사로를 거친 바닥으로 오분류하지 않음 |
| 좁은 기둥 | 폭 2 cm까지 BLOCKED. 셀보다 얇아도 놓치지 않는다 |
| 내려가는 단차 | `min_z`가 실제와 소수점 4자리 일치, BLOCKED 0 (가림 UNKNOWN이 정답) |
| Depth 노이즈 | σ 5 mm까지 오탐 0, 10 mm부터 가짜 BLOCKED 발생 |
| 셀 해상도 | 0.025 m면 2 cm 단차까지 CAUTION. CPU +25 %, 10 Hz 유지 |

부수적으로 확인된 것: 문서에서 근거로 삼은 **QoS 주장을 실험으로 검증**했다.
BEST_EFFORT 발행자 + RELIABLE 구독자 조합만 **수신 0개**였고, ROS가
`incompatible QoS. No messages will be sent to it` 경고를 냈다. 나머지 세 조합은
모두 정상 수신. 그래서 `input_qos`/`camera_info_qos` 기본값이 `sensor`다.

---

## 4. SKIPPED — 실행하지 않은 항목과 이유

| 항목 | 상태 | 이유 |
|---|---|---|
| 실제 RGB-D 카메라 입력 | **SKIPPED** | 카메라 미연결 |
| LIMO Pro 온보드 실행 | **SKIPPED** | 이번 범위에서 로봇 배포 금지 |
| 대상 아키텍처(arm64) 빌드 | **SKIPPED** | CPU 아키텍처는 arm64(Jetson Orin Nano)로 확인되었으나, 로봇에 접속한 적이 없고 arm64 빌드/실행을 수행한 적이 없다. arm64 테스트 컨테이너를 만들려면 arm64 베이스 이미지를 새로 내려받아야 하는데, 종량제(모바일 핫스팟) 회선이라 의도적으로 내려받지 않았다 |
| 실제 Astra 카메라 경로 (`limo_astra_terrain.launch.py`, `limo_camera_check.py` 라이브 모드) | **SKIPPED** | 카메라 미연결. launch·설정·점검 도구는 작성 완료, `--geometry` 모드만 실행 검증됨 |
| 실제 카메라 **2대** 동시 구동 | **SKIPPED** | 장비 없음. 합성 2대는 검증 완료 |
| USB 대역폭 (RGB-D 2대) | **SKIPPED** | 실측 불가. 한 컨트롤러에 2대를 물면 프레임 손실이나 열기 실패가 날 수 있다 |
| 두 카메라의 시리얼 ↔ `camera1`/`camera2` 매핑 | **SKIPPED** | 장비 없음 |
| 캘리브레이션 도구의 **실장비** 정확도 | **SKIPPED** | 합성 주입 오차로만 검증. 실제 바닥·실제 카메라에서 재확인 필요 |
| 카메라 간 `x`/`y`/`yaw` 정렬 | **미구현** | 평면 하나로는 구속되지 않는다. 자로 재거나 별도 타깃 절차 필요 |
| 사람까지의 **실제 거리 정확도** | **SKIPPED** | 검출기 가중치·카메라 없음. 투영 수식과 배관만 검증됨 |


| FastDEM 백엔드 연동 | **BLOCKED** | `grid_map_msgs` 미설치(sudo 필요) + upstream이 Humble만 검증. 빌드·실행·벤치마크 모두 미수행 |
| 사람 검출 **추론** | **DETECTOR_NOT_VALIDATED** | 카메라·가중치 없음. 인터페이스 배관은 `person_interface`로 검증했으나, 실제 추론은 한 번도 실행되지 않았다. 합성 패턴 출력은 추론 성공이 아니다 |
| footprint 반영 통과 판정 | **미완료** | LIMO Pro footprint·지상고 미실측. `inflation_radius_m: 0.0`, `footprint_validated: false` |
| 경사 주행 중 3D 자세 정합 | **미완료** | 실제 odometry/IMU 자세 입력 없음. 다중 프레임 누적은 기본 off(`accumulate: false`) |

---

## 5. 재현 명령 요약

```bash
cd /home/a/UGV/rescue-ugv-project

# 1) Jazzy 단위 테스트
source /opt/ros/jazzy/setup.bash
colcon build --packages-select capstone_terrain capstone_bringup capstone_people --symlink-install
colcon test --packages-select capstone_terrain capstone_people && colcon test-result --verbose

# 2) 합성 통합 테스트 (약 12분, 실제 노드를 띄운다)
source install/setup.bash
ROS_DOMAIN_ID=77 ros2 run capstone_bringup synthetic_integration_test.py

# 케이스 목록 / 개별 실행
ROS_DOMAIN_ID=77 ros2 run capstone_bringup synthetic_integration_test.py --list
ROS_DOMAIN_ID=77 ros2 run capstone_bringup synthetic_integration_test.py \
    --only dual_camera_calib_tool

# 2-1) 카메라 2대 데모를 눈으로
ros2 launch capstone_bringup synthetic_dual_demo.launch.py rviz:=true

# 2-2) 장착 기하 계산 (ROS 그래프 불필요)
ros2 run capstone_bringup limo_camera_check.py --geometry \
    --lens-height 0.20 --down-deg 30 --base-link-height 0.150
ros2 run capstone_bringup limo_camera_check.py --geometry \
    --lens-height 0.30 --down-deg 0 --base-link-height 0.150

# 3) Humble(22.04) 컨테이너 검증
scripts/humble_container.sh build
scripts/humble_container.sh test
```
