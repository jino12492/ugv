# 카메라 2대 구성 — 바닥용 + 사람용 RGB-D

| 역할 | 높이(바닥→렌즈) | 방향 | 용도 |
|---|---|---|---|
| **floor** | 0.20 m | 수평에서 **아래 30°** | 근거리 지형 |
| **person** | 0.30 m | **정면(0°)** | 사람 인지 + 원거리 지형 |

두 카메라 모두 RGB-D이며, **하나의 높이 지도에 함께 융합**된다.

---

## 1. 왜 둘을 융합하는가 — 커버리지 실측

`limo_camera_check.py --geometry`로 계산한 결과다 (Astra급 가정: 최소 측정거리
0.6 m, vFOV 45.5°).

| 카메라 | 바닥 관측 구간 | 근거리 사각지대 |
|---|---|---|
| floor (0.20 m, 30°↓) | **0.57 ~ 1.57 m** | ⚠️ 중심 시선 0.40 m가 최소거리 0.6 m 안쪽 |
| person (0.30 m, 0°) | **0.72 ~ 3.99 m** | OK (0.776 m ≥ 0.6 m) |

두 가지가 바로 보인다.

1. **사람용 카메라가 바닥을 더 넓게 본다.** 정면을 보지만 화면 아래쪽 광선이
   0.72 m 앞부터 바닥에 닿는다. 지형 지도의 주된 원거리 소스가 될 수 있다.
2. **바닥용 카메라의 근거리는 센서 최소거리에 잘린다.** 0.20 m / 30°는
   중심 시선조차 0.40 m라 0.6 m급 센서로는 못 잰다. 최소 측정거리를 실측해
   확인하고, 필요하면 장착을 조정하라.
   ```bash
   ros2 run capstone_bringup limo_camera_check.py --geometry \
       --lens-height 0.20 --down-deg 30 --min-range <실측값>
   ```

겹치는 **0.72 ~ 1.57 m** 구간이 상호 캘리브레이션의 신호원이다.

### 두 번째 카메라가 실제로 얼마나 보태는가 (실측)

평지에서 관측 셀 수 비교:

| `min_depth_m` | 1대 | 2대 | 증가율 |
|---|---|---|---|
| 0.10 m | 356 | 451 | +26.7 % |
| 0.60 m | 274 | 364 | **+32.8 %** |
| 0.80 m | 193 | 281 | **+45.6 %** |

센서 최소거리가 나쁠수록 기여가 커진다. 정면 카메라를 사람 인지 전용으로만
쓰는 것은 낭비다.

### 장착 오차는 2 cm 이내여야 한다 (실측)

사람 카메라의 믿는 높이에만 오차를 주입해 평평한 바닥을 관측한 결과:

| 주입 오차 | 결과 |
|---|---|
| ≤ 20 mm | 오탐 없음 |
| 30 mm | 가짜 CAUTION 121셀 |
| **40 mm** | **가짜 BLOCKED 142셀** |

측정된 `max_step`이 주입 오차와 정확히 같다. 따라서 규칙은 단순하다:
**두 카메라의 상대 장착 오차 < `caution_step_m`(기본 0.020 m)**.
자로 재서 이 정밀도를 보장하기는 어려우므로 `dual_camera_calib_check.py`가
사실상 필수다. 전체 표는 `docs/detection_limits.md`.

---

## 2. base_link는 지면이 아니다 (실측 확인됨)

저장소의 `limo_description` URDF를 xacro로 전개하고
`robot_state_publisher`를 실제로 띄워 TF를 읽은 결과:

```
base_footprint -> base_link          xyz = (0, 0, 0.150)
base_link      -> depth_camera_link  xyz = (0.084, 0, 0.300)  rpy = 0
base_link      -> laser_link         xyz = (0.103, 0, -0.034)
base_link      -> imu_link           xyz = (0, 0, -0.100)
```

따라서:

| 카메라 | 바닥→렌즈 | base_link 원점 높이 | **body_translation_z** |
|---|---|---|---|
| floor | 0.20 m | 0.150 m | **0.050 m** |
| person | 0.30 m | 0.150 m | **0.150 m** |

바닥 기준 높이를 그대로 `body_translation_z`에 넣으면 **카메라가 15 cm 위로
떠버린다.** 이 관계는 `test_camera_mount.cpp`의
`LimoBaseLinkOriginIsNotOnTheGround`가 잠그고 있다.

로봇에서 직접 확인하는 명령:
```bash
ros2 run tf2_ros tf2_echo base_footprint base_link
```

> ⚠️ 스톡 URDF의 `depth_camera_link`는 **지면 0.45 m, 내림각 0°**다. 우리
> 장착(0.20 m/30°, 0.30 m/0°)과 전혀 다르다. URDF의 카메라 TF를 그대로
> 믿으면 안 된다. 또 URDF는 optical frame을 `depth_link`라 부르는데 드라이버는
> `cameraN_depth_optical_frame`으로 stamp하므로 **둘 사이에 TF 경로가 없다.**

---

## 3. 벤더 다중 카메라 launch의 두 가지 함정

`/home/a/UGV/src/ros2_astra_camera/astra_camera/launch/multi_dabai.launch.py`를 그대로 쓰면
안 된다.

### 함정 1 — 남의 시리얼 번호가 하드코딩돼 있다

```python
serial_number1 = "AU1D41100NH"
serial_number2 = "AU094930073"
```

동일 모델 2대는 시리얼로만 구분된다. 내 장비 시리얼을 먼저 확인해서 바꿔라.

```bash
ros2 run astra_camera list_devices_node
# Device connected: ... / URI: ... / Serial number: XXXXXXXX
```

시리얼이 틀리면 어느 카메라가 `camera1`이 될지 실행마다 달라질 수 있고,
그러면 바닥용/사람용 장착 TF가 서로 뒤바뀐다.

### 함정 2 — 카메라 간 TF가 전부 0인 더미다

```python
# dummy static transformation from camera1 to camera2
arguments=["0","0","0","0","0","0","camera1_link","camera2_link"]
```

두 카메라를 **같은 지점에 겹쳐 놓는다.** 이 상태로 융합하면 지도가 망가진다.
우리 구성에서는 이 더미 TF를 쓰지 않고, 각 카메라의 장착 TF를
`base_link` 기준으로 따로 발행한다 (`publish_mount_tf:=true`).

### 그 밖에 확인된 드라이버 사실

| 항목 | 값 | 근거 |
|---|---|---|
| 네임스페이스/토픽 | `/camera1/depth/image_raw`, `/camera2/...` | `multi_dabai.launch.py` |
| optical frame | `camera1_depth_optical_frame` 등 | `ob_camera_node.cpp:253` |
| Depth encoding | `16UC1` = **밀리미터** | `ob_camera_node.cpp:229` |
| Depth·CameraInfo QoS | **둘 다 BEST_EFFORT** | `ob_camera_node.cpp:303,306` |
| `depth_align` | true (기본) → depth에 **컬러 optical frame**이 찍힘 | `dabai_params.yaml`, `ob_camera_node.cpp:445` |
| `publish_tf` | False (기본) → 드라이버가 TF를 안 낸다 | `dabai_params.yaml` |
| timestamp | `node_->now()` = **수신 시각** | `ob_camera_node.cpp:434` |

USB 대역폭도 확인해야 한다. RGB-D 2대를 한 USB 컨트롤러에 물리면 대역폭이
모자라 한쪽이 프레임을 흘리거나 열리지 않을 수 있다. 두 카메라를 서로 다른
USB 버스에 꽂고, 필요하면 해상도/FPS를 낮춰라. LIMO Pro의 온보드 컴퓨터는
NVIDIA Jetson Orin Nano이므로, `lsusb -t`로 이 보드의 실제 USB 버스/컨트롤러
토폴로지를 확인하고 두 카메라가 서로 다른 버스에 물리도록 배치해야 한다.
**이 항목은 이번에 검증하지 못했다 (장비 없음, 로봇 미접속).**

---

## 4. 실행

```bash
# 합성 2대 데모 (장비 불필요)
ros2 launch capstone_bringup synthetic_dual_demo.launch.py rviz:=true

# 실제 센서 최소거리를 흉내내서
ros2 launch capstone_bringup synthetic_dual_demo.launch.py min_depth_m:=0.6

# 장착 오차를 일부러 주입해서 어떻게 보이는지
ros2 launch capstone_bringup synthetic_dual_demo.launch.py person_z_error_m:=0.06
ros2 launch capstone_bringup synthetic_dual_demo.launch.py person_pitch_error_deg:=2.0
```

설정 파일:

| 파일 | 용도 |
|---|---|
| `device_synthetic_dual.yaml` | 합성 2대 (base_link를 바닥에 두는 **합성 전용 가정**) |
| `device_limo_dual.yaml` | LIMO 2대 일반 템플릿 |
| `device_limo_dual_astra.yaml` | 벤더 `camera1`/`camera2` 이름에 맞춘 설정 |

---

## 5. 캘리브레이션 절차

### 5.1 이 방법이 쓰는 기준 타깃: 평평한 바닥

체커보드가 없어도 된다. **평평하고 빈 바닥 위에 로봇을 세우면**, 바닥을 보는
모든 카메라는 중력 정렬 기준 프레임에서 바닥을 `z = 0` 평면 + 위쪽 법선으로
재구성해야 한다. 그렇지 않은 만큼이 장착 오차다.

```bash
# 로봇을 평평한 바닥에 세우고, 카메라 2대를 띄운 뒤
ros2 run capstone_bringup dual_camera_calib_check.py \
    --reference-frame base_footprint \
    --cameras floor person \
    --depth-topics /camera1/depth/image_raw /camera2/depth/image_raw \
    --info-topics  /camera1/depth/camera_info /camera2/depth/camera_info
```

출력은 카메라별로 이렇게 나온다.

```
[person]
  바닥 높이 @x=1.15 : -0.0368 m   (정답 0)
  기울기          : pitch -2.000°  roll +0.000°  총 2.000°
  ▶ 기울기 오차 2.000° (pitch -2.000°)
     현재 TF가 믿는 내림각 : 2.000°
     보정값               : mount_down_angle_deg = 0.000°
  ▶ 높이 오차 -0.0368 m: body_translation_z 를 +0.0368 m 만큼 보정하라
```

그리고 두 카메라의 상대 오차를 따로 보고한다 — **융합 지도에서 실제로 문제가
되는 값**이다.

### 5.2 보정 순서

각도 오차는 높이 판독값까지 함께 틀어지게 만들므로 **반드시 순서를 지켜라.**

1. **각도 먼저.** `mount_down_angle_deg`를 도구가 알려준 보정값으로 바꾼다.
   부호 규약: `보정값 = 현재값 + fitted_pitch`.
   이 관계는 합성 장비에 오차를 주입해 확인했다
   (`+2.0°` 주입 → `pitch −2.000°`, `−1.5°` 주입 → `pitch +1.500°`).
2. **다시 실행.** 각도가 0에 가까워졌는지 확인한다.
3. **그 다음 높이.** 남은 `z` 오차만큼 `body_translation_z`를 보정한다.
4. **다시 실행.** 두 값 모두 허용 오차 안에 들면 각 카메라의
   `body_translation_calibrated: true`, 전체 `calibration_validated: true`로
   올린다.
5. **상대 오차 확인.** `floor vs person`의 높이 불일치가 `terrain.max_step_m`
   (기본 0.04 m)보다 작아야 한다. 크면 겹치는 구간에서 **가짜 단차**가 생겨
   BLOCKED로 잘못 판정된다.

### 5.3 이 방법이 알 수 없는 것

평면 하나는 3자유도만 구속한다. **알 수 있는 것**: 높이(z), pitch, roll.
**알 수 없는 것**: 바닥을 따라가는 `x`/`y` 이동과 `yaw`.

- `x`/`y`는 자로 재라. base_link 원점 기준이며, URDF에서 base_link가 어디인지
  먼저 확인해야 한다.
- `yaw`는 두 카메라가 함께 보는 **수직 모서리**(문틀, 기둥)를 이용해 확인할 수
  있다. 두 카메라의 점군에서 같은 모서리의 `y` 위치가 어긋나면 yaw 오차다.
  이 절차는 **이번에 구현하지 않았다.**
- 기준 프레임 자체가 기울어져 있으면 모든 카메라가 똑같이 틀리게 나온다.
  이 방법은 **상대 오차에는 강하지만 공통 오차에는 눈이 멀다.**
- 바닥이 실제로 평평해야 한다. 기울어진 바닥에서 돌리지 마라.

### 5.4 검증 상태

도구 자체는 합성 장비에서 **알려진 오차를 주입해 검증했다.**

| 주입한 오차 | 도구가 복원한 값 |
|---|---|
| 높이 +0.050 m | `+0.0500 m`, 보정값 `+0.3000 m`(= 참값) |
| 높이 +0.060 m | `+0.0600 m` |
| 각도 +2.0° | `pitch −2.000°`, 보정값 `0.000°`(= 참값) |
| 각도 −1.5° | `pitch +1.500°` |
| 오차 없음 | `+0.0000 m`, `0.000°`, 잔차 RMS `0.00 mm` |

통합 테스트 `dual_camera_calib_tool`이 이 값들을 회귀 검사한다.
**실제 카메라에서는 아직 검증되지 않았다.**

---

## 6. 사람 3D 위치 (RGB-D라서 가능해진 것)

사람용이 RGB-D가 되면서, 앞서 "미검증"으로 남겼던 **2D LiDAR 융합이 필요
없어졌다.** 검출 bbox와 정렬된 depth가 같은 광학 프레임에 있으므로 3D 위치가
직접 계산된다.

```bash
ros2 launch capstone_people person_detection.launch.py \
    enable_person_detection:=true enable_person_range:=true \
    image_topic:=/camera2/color/image_raw \
    depth_topic:=/camera2/depth/image_raw \
    depth_camera_info_topic:=/camera2/depth/camera_info
```

출력: `/perception/person/detections_3d` (`vision_msgs/Detection3DArray`).

정직하게 처리하는 것들:

- bbox 전체가 아니라 **중앙 패치의 median**을 쓴다. 박스에는 항상 배경이
  섞이고, 평균을 쓰면 사람과 뒷벽 사이 아무것도 없는 곳이 답으로 나온다.
- 패치의 깊이 산포가 크면 `AMBIGUOUS_DEPTH`로 **거절한다.** 사람과 배경을
  같이 물었다는 뜻이다.
- 유효 픽셀이 부족하면 `TOO_FEW_VALID_PIXELS`. **못 잰 사람은 거리 0의 사람이
  아니다.** 위치를 지어내지 않는다.
- depth 해상도가 컬러와 다르면 `DEPTH_NOT_ALIGNED`로 거절한다.
- 나오는 값은 사람의 **보이는 표면까지의 거리**이지 무게중심이 아니다.

검증 상태: 투영 수식은 단위 테스트 10개로 검증했고(mm/m 등가성, 배경 혼입
거절, median 아웃라이어 내성 포함), 수신·단위변환 배관은 통합 테스트
`person_range_interface`로 검증했다. **실제 사람에 대한 거리 정확도는 검증되지
않았다** — 검출기 가중치도 카메라도 없다. `range_validated`는 실제 추론이
한 번이라도 성공하기 전까지 `False`로 남는다.

---

## 7. 실장비에서 아직 미확인인 것

- 두 카메라의 시리얼 번호와 `camera1`/`camera2` 매핑
- 각 유닛의 실제 최소/최대 측정거리
- `body_translation_x`, `y` (자로 실측 필요)
- yaw 정렬
- USB 대역폭이 RGB-D 2대를 감당하는지 (Jetson Orin Nano의 실제 USB 버스 구성은 `lsusb -t`로 확인 필요)
- `depth_align: true`에서 실제로 찍히는 frame_id
- LIMO Pro의 footprint·최저 지상고
