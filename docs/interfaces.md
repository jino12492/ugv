# 인터페이스 계약 — capstone_terrain / capstone_people

이 문서는 **우리 패키지가 발행하는 출력**의 정의다. 여기 적힌 토픽 이름은
우리 출력 인터페이스이며, 실제 카메라 드라이버의 토픽 이름이 아니다.
입력 토픽 이름은 `config/device_*.yaml`에서 설정한다.

---

## 1. 바닥 지형 파이프라인 (`terrain_mapper`)

### 1.0 카메라 1대 vs 여러 대

`terrain_mapper`는 **여러 대의 카메라를 하나의 높이 지도에 융합**할 수 있다.

```yaml
terrain_mapper:
  ros__parameters:
    cameras: ["floor", "person"]     # 비우면 단일 카메라 하위호환 모드
    floor.input_mode: "depth"
    floor.depth_topic: "/camera1/depth/image_raw"
    floor.min_depth_m: 0.10
    person.input_mode: "depth"
    person.depth_topic: "/camera2/depth/image_raw"
```

- `cameras`가 **비어 있으면** 최상위 파라미터(`input_mode`, `depth_topic`, …)를
  쓰는 기존 단일 카메라 동작 그대로다. 기존 설정·launch는 수정 없이 동작한다.
- `cameras`가 있으면 각 이름 아래에 `<name>.<파라미터>`로 지정하고, 지정하지
  않은 값은 최상위 값을 기본값으로 상속한다.
- 카메라별로 **독립적인** 것: intrinsics, 유효거리 게이트, QoS, 카운터, 상태.
  초점거리도 유효범위도 고장 양상도 카메라마다 다르므로 절대 공유하지 않는다.
- 공유되는 것: 지도, TF 버퍼, 시간 역행 감지, 발행 타이머.
- `<name>.enabled: false`로 개별 카메라를 끌 수 있다. 꺼진 카메라는 대수에
  포함되지 않으므로, 한 대만 켜두면 단일 카메라와 똑같이 동작한다
  (진단의 `cameras_active` 참고).

**중요한 동작 변화**: 카메라가 2대 이상이면 `accumulate: false`의 "프레임마다
지도 비우기"가 **자동으로 꺼진다.** 그렇지 않으면 카메라 A의 프레임이 카메라
B의 기여를 지워버리기 때문이다. 이때 지도 신선도는 `map.ttl_sec`가 관리한다.
현재 동작은 진단의 `single_frame_clear`로 확인할 수 있다.

### 1.0.1 ⚠️ params 파일의 노드 키 선택 — 조용히 물리는 함정

ROS 2는 여러 params 파일을 줄 때 **파일 순서보다 노드 키의 구체성을 우선**한다.
`terrain_mapper:`처럼 노드 이름으로 쓴 섹션은, 뒤에 오는 `/**:` 와일드카드
설정을 **이긴다.**

`launch_ros`는 `parameters=[..., {오버라이드}]`의 dict를 `/**:` 키를 가진 임시
파일로 만든다. 따라서 device 설정을 노드 이름으로 쓰면 **launch 인자가 조용히
무시된다.** 에러도 경고도 없고 예전 값이 그대로 쓰인다.

이 저장소에서 실제로 겪은 일이다: `min_depth_m:=0.8`을 줘도 노드는 계속 `0.1`을
썼고, `ros2 param get`으로 확인하고 나서야 알았다.

그래서 규칙은:

- **launch 인자로 덮어쓸 수 있어야 하는 값**은 `/**:` 아래에 둔다
  (`terrain_algorithm.yaml`, `device_*_dual.yaml`의 mapper 섹션).
- **노드마다 값이 달라야 하는 것**만 노드 이름으로 쓴다
  (`floor_camera_mount_tf:`, `person_camera_mount_tf:`).

통합 테스트 `launch_override_takes_effect`가 이 회귀를 잡는다.

### 1.1 입력

| 파라미터 | 타입 | 의미 |
|---|---|---|
| `input_mode` | `depth` \| `pointcloud` | 배타적 선택 |
| `depth_topic` | `sensor_msgs/msg/Image` | `input_mode=depth`일 때 |
| `camera_info_topic` | `sensor_msgs/msg/CameraInfo` | 위 Depth 스트림에 **대응하는** CameraInfo |
| `pointcloud_topic` | `sensor_msgs/msg/PointCloud2` | `input_mode=pointcloud`일 때 |
| `input_qos` | `sensor` \| `reliable` | `sensor` = BEST_EFFORT/KEEP_LAST(5) |

`input_qos` 기본값이 `sensor`인 이유: 대부분의 RGB-D 드라이버는 BEST_EFFORT로
발행한다. RELIABLE 구독자는 그런 publisher와 **매칭 자체가 되지 않으며**, 증상이
"토픽 이름이 틀린 것"과 구분되지 않는다. 실제 값은
`ros2 topic info -v <topic>`으로 확인한 뒤 맞춘다.

CameraInfo는 시간 동기화가 아니라 **캐시**한다. CameraInfo를 Depth보다 훨씬
느리게 발행하는 드라이버에서 모든 Depth 프레임이 버려지는 것을 막기 위해서다.
`camera_info_max_age_sec > 0`으로 설정하면 캐시 나이를 제한할 수 있다(기본 0 = 무제한).

### 1.2 Depth 단위 계약 (REP 118)

| encoding | 단위 | 무효값 |
|---|---|---|
| `16UC1`, `mono16` | **밀리미터(uint16)** | raw `0` |
| `32FC1` | **미터(float32)** | `0`, `NaN`, `Inf` |

- 스케일은 정확히 한 번만 적용된다(`× 1e-3`는 uint16 경로에서만).
- 그 외 encoding은 **거부**한다(`UNSUPPORTED_ENCODING`). 임의로 재해석하지 않는다.
- 여기서 다루는 depth는 **광학축 Z-depth**이며, 렌즈에서 점까지의 Euclidean
  range가 아니다. `input_mode=pointcloud`의 거리 게이트는 반대로 Euclidean
  range를 쓴다 — 서로 다른 물리량이므로 임계값 의미도 다르다.
- CameraInfo가 없거나(`fx`, `fy` 비정상, 해상도 불일치) 유효하지 않으면
  **초점거리를 지어내지 않고** 프레임을 버리며 진단을 낸다.
- `CameraInfo.P[0]/P[5]`가 유효하면 rectified projection matrix를, 아니면 `K`를
  사용한다. 어느 쪽을 썼는지는 진단의 `camera_info_source`로 노출된다.
- CameraInfo 해상도가 Depth 이미지 해상도와 다르면 거부한다
  (`CAMERA_INFO_RESOLUTION_MISMATCH`). raw depth와 RGB-aligned depth의
  CameraInfo를 섞어 쓰는 사고를 막는다.

### 1.3 좌표계와 시간

- 모든 입력은 `header.frame_id`와 **측정 시각**에 대응하는 TF로 변환한다.
  움직이는 로봇에서 최신 TF를 무조건 대입하지 않는다.
- TF가 없거나 시간 범위 밖이면 해당 프레임을 **버리고** `TF_UNAVAILABLE`을
  진단으로 낸다. identity TF로 대체하지 않는다.
- 누적 지도는 중력 방향이 일관된 `map_frame`(기본 `odom`)에 있으며,
  로봇 주변으로 이동하는 rolling window다. 이동은 셀 격자에 스냅된
  **정수 시프트**이므로 높이가 재샘플링되지 않는다.
- 시간이 역행하면(bag loop, clock reset) 지도를 **초기화**한다.
- **마지막 측정 시각과 발행 시각은 다르다.** OccupancyGrid와 elevation cloud의
  `header.stamp`는 발행 시각이고, 마지막 측정 시각은 진단의
  `last_measurement_stamp_sec`에 따로 노출된다. `/terrain/points_filtered`만
  측정 시각으로 stamp된다.

### 1.4 카메라 장착 기하 (`camera_mount_tf`)

사용자 의미의 값만 설정한다.

| 파라미터 | 의미 |
|---|---|
| `mount_down_angle_deg` | 중심 시선이 **수평에서 아래로** 내려간 각도. 30 = 30° 아래 |
| `lens_height_above_ground_m` | **바닥에서 렌즈 중심까지** 높이 (0.20 m) |
| `body_translation_{x,y,z}` | **base_link 원점 기준** 카메라 위치 |
| `body_translation_calibrated` | 위 값이 실측/URDF에서 온 것인지 |

`lens_height_above_ground_m`과 `body_translation_z`는 **다른 값이다.**
base_link가 지면에 있다는 보장이 없기 때문이다. 합성 데모에서만 base_link를
바닥(z=0)에 두었기 때문에 두 값이 우연히 같다.

회전은 RPY를 추측하지 않고 유도한다:

```
R_body_optical = Ry(+down_rad) · R_body_opticalForward
R_body_opticalForward : x_opt → −y_body,  y_opt → −z_body,  z_opt → +x_body
```

REP-103 body 축에서 **+y축 둘레의 양의 회전이 +x를 아래로 눕힌다.** 즉
"물리적으로 아래 30°"는 body frame RPY의 **pitch = +30°** 이지 −30°가 아니다.
이 부호는 `test_camera_mount.cpp`의 `DownIsPositivePitchAboutBodyY`가 잠근다.

검증된 수치: 렌즈 0.20 m, 아래 30°, 광학좌표 `(0, 0, 0.40)`
→ 지면 테스트 좌표 `(0.34641016, 0, 0)`.
이는 **중심 시선 하나**의 값이며 화면 전체 관측 범위를 뜻하지 않는다.

실장비에서 `robot_state_publisher`가 이미 이 TF를 발행하면
`publish_mount_tf:=false`로 두어야 한다. 한 TF edge에 publisher가 둘이면
TF 트리가 망가진다.

### 1.5 출력

| 토픽 | 타입 | 내용 |
|---|---|---|
| `/terrain/points_filtered` | `sensor_msgs/msg/PointCloud2` | 방금 지도에 들어간 프레임의 점군, `map_frame`, **측정 시각** stamp. 카메라가 여러 대면 **한 메시지에 한 카메라 것만** 담겨 번갈아 나온다(합쳐진 점군이 아니다). 지도 자체는 `/terrain/elevation_cloud` |
| `/terrain/elevation_cloud` | `sensor_msgs/msg/PointCloud2` | 높이 지도. **관측된 셀 1개당 점 1개** |
| `/terrain/traversability` | `nav_msgs/msg/OccupancyGrid` | 기하학적 위험도 |
| `/terrain/debug_markers` | `visualization_msgs/msg/MarkerArray` | UNKNOWN 셀 표시 |
| `/terrain/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 상태·카운터 |

`/terrain/points_filtered`, `/terrain/elevation_cloud`,
`/terrain/debug_markers`는 구독자가 있을 때만 발행한다.

#### `/terrain/elevation_cloud` 필드

`grid_map_msgs`를 하드 의존성으로 넣지 않기 위해(호스트 미설치, sudo 필요)
높이 지도를 **셀당 한 점**의 PointCloud2로 발행한다. 각 레이어가 field이므로
RViz에서 "Channel Name"만 바꾸면 레이어를 전환할 수 있다.

| field | 단위 | 의미 |
|---|---|---|
| `x`, `y` | m | 셀 중심 (`map_frame`) |
| `z` | m | 셀 높이 = 그 셀에 들어온 점들의 **평균** |
| `slope_deg` | ° | 국소 평면 `z = ax + by + c`의 `atan(√(a²+b²))` |
| `roughness_m` | m | **fitting된 경사면 기준** 잔차의 RMS |
| `step_m` | m | 8-이웃 셀과의 최대 높이 차 |
| `age_sec` | s | 마지막 관측 이후 경과 |
| `status` | — | `-1` UNKNOWN, `0` CLEAR, `1` CAUTION, `2` BLOCKED |

미관측 셀은 이 cloud에 **아예 들어가지 않는다.** 보간·hole filling을 하지
않으므로 "값이 없는 곳"과 "값이 0인 곳"이 섞이지 않는다.

`roughness_m`을 수평면이 아니라 fitting된 경사면 기준으로 계산하는 이유는,
깨끗한 경사로가 "거친 바닥"으로 오분류되는 것을 막기 위해서다.
`step_m`은 평면 fitting 결과가 아니라 이웃 셀 높이에서 직접 계산하므로,
턱이 완만한 경사로 뭉개지지 않는다.

#### `/terrain/traversability` 값 매핑

| 값 | 상태 | 의미 |
|---|---|---|
| `0` | `GEOMETRICALLY_CLEAR` | 현재 설정한 **기하학적** 조건을 통과 |
| `50` | `CAUTION` | 경계값 또는 셀 내부 높이 충돌 |
| `100` | `BLOCKED` | 경사/거칠기/단차/수직면 조건 위반 |
| `-1` | `UNKNOWN` | 미관측·관측 부족·만료·이웃 부족 |

**이 값은 우리가 정의한 것이다.** 학습된 충돌 확률이 아니고, Nav2 내부 cost와
같은 것도 아니다. Nav2로 자동 연결하지 않으며 UNKNOWN을 자유공간으로 바꾸는
설정도 제공하지 않는다.

`GEOMETRICALLY_CLEAR`는 마찰, 연약지반, 투명체, 젖은 바닥 등의 안전을
보장하지 않는다. 이번 출력은 **기하학적 인지 결과**다.

#### UNKNOWN의 의미 (안전상 중요)

Depth가 없는 곳은 UNKNOWN이다. **구덩이라고 확정하지도, 안전한 평지라고
확정하지도 않는다.** 다음은 서로 다른 상태이며 결코 합쳐지지 않는다.

- 실제로 더 낮게 **관측된** 바닥 → 낮은 `z` 값을 가진 CLEAR/CAUTION/BLOCKED
- 그냥 **안 보이는** 곳(가림, depth dropout, 사각지대) → UNKNOWN

footprint inflation은 UNKNOWN 셀을 절대 덮어쓰지 않는다. 미관측 셀이 이웃
때문에 "알려진 상태"로 승격되면 안 되기 때문이다.

#### 셀 품질 지표에 대한 경계

`height`는 셀에 들어온 점들의 평균이고, 내부적으로 `n`(관측 수),
`h_min`/`h_max`, Welford 분산을 유지한다. **분산은 그 셀 측정값의 산포일
뿐이며 확률적으로 보정된 confidence가 아니다.** 점 하나짜리 셀은 분산이 0이지만
신뢰할 수 없으므로, `map.min_observations` 미만인 셀은 아예 UNKNOWN으로 둔다.

한 셀 안 높이 산포가 `map.vertical_conflict_m`을 넘으면 그 셀은 수직면/턱을
걸치고 있다는 뜻이므로 `height` 평균이 하나의 면을 설명하지 못한다. 이런 셀은
자유공간으로 평균내지 않고 CAUTION 또는 BLOCKED로 남긴다.

#### `/terrain/diagnostics` 구조 (다중 카메라)

`DiagnosticArray.status`는 다음 순서로 채워진다.

| 인덱스 | name | 내용 |
|---|---|---|
| `0` | `terrain_mapper` | 전체 집계. 단일 카메라 시절 키를 그대로 유지 |
| `1..N` | `terrain_mapper: <카메라이름>` | 카메라별 상태 |

집계 status에만 있는 키: `cameras`, `camera_names`, `single_frame_clear`,
`multi_camera_extrinsics`(2대 이상일 때). `frames_*`, `tf_failures`,
`points_inserted_last_frame`는 모든 카메라의 **합**이다.

카메라별 status에는 `enabled`, `topic`, `sensor_frame`, `range_gate_m`,
`camera_info_frame`, `depth_camerainfo_frame_match`가 개별로 들어간다.
한 대만 고장났을 때 어느 쪽인지 바로 식별하기 위해서다.

#### `/terrain/diagnostics` 주요 키

| key | 의미 |
|---|---|
| `last_status` | `OK`, `NO_CAMERA_INFO`, `UNSUPPORTED_ENCODING`, `BAD_PAYLOAD_SIZE`, `CAMERA_INFO_RESOLUTION_MISMATCH`, `TF_UNAVAILABLE`, `CAMERA_INFO_STALE`, `EMPTY_FRAME_ID`, `NO_INPUT` |
| `input_stale`, `seconds_since_input` | 입력 끊김 |
| `last_measurement_stamp_sec` vs `publish_stamp_sec` | 오래된 관측이 최신처럼 보이지 않게 분리 |
| `frames_received/integrated/dropped`, `tf_failures`, `time_resets` | 카운터 |
| `valid_point_ratio` | 유효점 비율 |
| `cells_observed`, `cells_expired_total`, `cells_clear/caution/blocked/unknown` | 지도 상태 |
| `camera_info_source` | `CameraInfo.P` / `CameraInfo.K` / `NONE` |
| `mount_calibration` | `VALIDATED` / `UNCALIBRATED` |
| `footprint` | `VALIDATED` / `NOT_VALIDATED` |

`mount_calibration` 또는 `footprint`가 검증되지 않은 동안 진단 level은 절대
`OK`가 되지 않고 `WARN`으로 유지된다.

### 1.6 합성 장면 생성기 (`synthetic_scene_publisher.py`)

장비 없이 위 계약 전체를 구동하기 위한 결정적 입력 생성기다. 미리 만든 정답
지도를 발행하는 것이 아니라, 알려진 해석적 지형을 **레이캐스팅해서 Depth
이미지로 렌더링**하고 그것을 실제 파이프라인에 통과시킨다.

| 파라미터 | 기본 | 의미 |
|---|---|---|
| `scene` | `flat` | `flat`/`ramp`/`step_up`/`drop_off`/`post`/`occluded` |
| `depth_encoding` | `32FC1` | `32FC1`(m) 또는 `16UC1`(mm) |
| `depth_noise_std_m` | `0.0` | 가우시안 깊이 노이즈 |
| `hole_fraction` | `0.0` | 무작위 무효 깊이 비율 |
| `publish_pointcloud` | `false` | 같은 장면을 `/camera/depth/points`로도 발행 |
| `motion` | `static` | `forward`면 가짜 odometry로 전진 |
| `seed` | `20260908` | 고정 시드 |

장착 회전을 여기서 다시 구현하지 않는다. C++ `camera_mount_tf`가 발행한 TF를
조회해서 쓰므로, 생성기와 mapper가 30° 규약에 대해 어긋날 수 없다.

불연속(수직면)에서는 선형보간 대신 **이분법**으로 첫 교차점을 찾는다.
선형보간은 공중에 뜬 점을 만들어 6 cm 턱을 완만한 경사로 뭉개기 때문이다.

가짜 odometry(`motion:=forward`)는 **합성 모드 전용**이며 실장비 config에는
존재하지 않는다.

### 1.7 발행하지 않는 것

`terrain_mapper`와 `camera_mount_tf`는 `geometry_msgs/msg/Twist`,
`/cmd_vel`, 그 밖의 어떤 구동 명령 publisher도 advertise하지 않는다.
통합 테스트 `no_motion_publisher`가 ROS graph와 `ros2 node info`로 이를 확인한다.

정지가 필요한 상태를 출력하더라도 이번 구현은 모터 제어에 연결되어 있지 않다.

---

### 1.8 여러 카메라의 장착 TF

카메라마다 `camera_mount_tf` 인스턴스를 하나씩 둔다. 노드 이름을 다르게 하고
설정 파일에서 노드 이름으로 파라미터를 준다.

```yaml
floor_camera_mount_tf:
  ros__parameters:
    child_frame: "camera1_depth_optical_frame"
    mount_down_angle_deg: 30.0
    lens_height_above_ground_m: 0.20
    body_translation_z: 0.050        # = 0.20 - base_link 높이 0.150
person_camera_mount_tf:
  ros__parameters:
    child_frame: "camera2_depth_optical_frame"
    mount_down_angle_deg: 0.0
    lens_height_above_ground_m: 0.30
    body_translation_z: 0.150        # = 0.30 - 0.150
```

`body_translation_z`와 `lens_height_above_ground_m`이 다른 값이라는 점은
2대 구성에서 두 배로 중요하다. 두 카메라가 각각 15 cm씩 틀리면 상대 오차는
상쇄되어 보이지만 지도 전체가 지면에서 떠 있게 된다.

## 2. 사람 인지 모듈 (`capstone_people`)

바닥 파이프라인과 **동기화되어 있지 않다.** 사람 카메라가 없어도 바닥
파이프라인은 정상 동작한다.

| 항목 | 값 |
|---|---|
| 노드 | `person_detector` |
| 기본값 | `enable_person_detection: false`, `backend: "null"` |
| 입력 | `image_topic` (`sensor_msgs/msg/Image`), 기본 `/person_camera/image_raw` |
| 출력 | `/perception/person/detections` (`vision_msgs/msg/Detection2DArray`) |
| 진단 | `/perception/person/diagnostics` (`diagnostic_msgs/msg/DiagnosticArray`) |

- 비활성화 상태에서도 노드는 살아 있고 `DISABLED` 진단을 낸다. 어떤 카메라
  디바이스도 열지 않고 이미지 토픽도 구독하지 않는다.
- 검출 결과는 **입력 이미지의 header**(stamp, frame_id)로 stamp된다.
  `now()`를 쓰지 않는다.
- 검출이 없으면 그 프레임에 대해 **빈** `Detection2DArray`를 발행한다.
  이전 검출을 재사용하거나 latch하지 않는다.
- `NullBackend`가 빈 리스트를 반환하는 것은 **"추론을 하지 않았다"**는 뜻이지
  "사람이 없다"는 뜻이 아니다. 실제 추론이 한 번이라도 성공하기 전에는
  `is_validated=False`이며 진단에 `DETECTOR_NOT_VALIDATED`가 표시된다.
- **3D 위치 추정 (`enable_person_range`, 기본 off)**: 사람용 카메라가 RGB-D일
  때, 정렬된 depth에서 검출 bbox의 3D 위치를 계산해
  `/perception/person/detections_3d` (`vision_msgs/Detection3DArray`)로 낸다.
  좌표는 depth 카메라의 **광학 프레임** 기준이다.
  - bbox 전체가 아니라 **중앙 패치의 median**을 쓴다(기본 40%). 박스에는 항상
    배경이 섞이고, 평균은 사람과 뒷벽 사이 빈 공간을 답으로 낸다.
  - 패치 깊이 산포가 `range_max_depth_spread_m`를 넘으면 `AMBIGUOUS_DEPTH`로
    **거절**한다.
  - 유효 픽셀이 부족하면 `TOO_FEW_VALID_PIXELS`. **못 잰 사람은 거리 0의
    사람이 아니다** — 위치를 지어내지 않고 2D 검출만 남긴다.
  - depth 해상도가 컬러와 다르면 `DEPTH_NOT_ALIGNED`로 거절한다.
  - 값의 의미는 사람의 **보이는 표면까지의 거리**이며 무게중심이 아니다.
  - 진단 키: `range_enabled`, `range_validated`, `last_range_status`,
    `positions_last_frame`, `depth_stale`, `depth_frame_id`.
    `range_validated`는 실제로 위치가 한 번이라도 산출되기 전까지 `False`다.
- 2D LiDAR 융합 기반 거리 추정은 제공하지 않는다. 정면 RGB bbox와 2D LiDAR 한 방향 거리만으로는
  그 거리가 사람의 거리라고 단정할 수 없다. camera-LiDAR 외부 보정, 시각 대응,
  스캔 평면 높이, 복수 사람/벽/다리 가림의 데이터 연관이 **모두 미검증**이다.
- `/cmd_vel` 등 구동 명령 publisher가 없고 `/dev/video*`를 직접 열지 않는다.
