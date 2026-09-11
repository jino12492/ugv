# LIMO Pro 실제 카메라로 지형 지도 만들기

이 문서는 **실제 RGB-D 카메라를 연결해서** 바닥 지도를 확인하는 절차다.
차체를 움직이지 않고, `/cmd_vel`을 발행하지 않는다.

> 아래 토픽·frame·encoding 값은 이 저장소에 들어 있는 벤더 드라이버
> `/home/a/UGV/src/ros2_astra_camera`의 **소스에서 읽은 것**이지, 실제 하드웨어에서
> 측정한 값이 아니다. 반드시 0단계 사전 점검으로 확인하라.

---

## 0. 먼저 알아야 할 것 — 20cm / 30°는 이 센서에 안 맞을 수 있다

가장 중요한 사전 확인이다. 카메라를 달기 **전에** 실행하라.

```bash
ros2 run capstone_bringup limo_camera_check.py --geometry
```

Astra(Dabai)급의 흔한 사양(최소 측정거리 0.6 m, vFOV 45.5°)을 가정하고
**렌즈 높이 0.20 m / 아래 30°** 를 넣으면 결과는 이렇다.

```
중심 시선 바닥 교차 : 0.346 m 앞 (직선거리 0.400 m)
화면 최하단 광선    : 0.152 m 앞 (직선거리 0.251 m)
화면 최상단 광선    : 1.572 m 앞 (직선거리 1.585 m)
▶ 실제로 측정 가능한 바닥 구간 : 약 0.566 m ~ 1.572 m 앞

[FAIL] 근거리 사각지대: 화면 최하단 직선거리 0.251 m < 최소 측정거리 0.60 m
[FAIL] 중심 시선조차 최소 측정거리 안쪽 (0.400 m < 0.60 m)
```

즉 **화면 중앙이 보는 바닥이 센서 최소 측정거리보다 가깝다.** 이 상태로
그냥 돌리면 지도의 상당 부분이 UNKNOWN으로 남고, "코드가 고장났나"로
오해하기 쉽다. 실제로는 기하학적으로 예상된 결과다.

선택지는 셋이다.

1. **최소 측정거리를 실측한다.** 위 0.6 m는 가정값이다. 실제 유닛의 값을
   재서 `--min-range` 에 넣고 다시 계산하라. 값이 더 짧으면 문제가 아니다.
2. **장착을 바꾼다.** 카메라를 더 높이 달거나 내림각을 줄인다. 두 값을
   `--lens-height`, `--down-deg` 로 바꿔가며 관측 구간을 확인할 수 있다.
   ```bash
   ros2 run capstone_bringup limo_camera_check.py --geometry \
       --lens-height 0.35 --down-deg 20 --min-range 0.6
   ```
3. **그대로 두되 한계를 인정한다.** 0.57 m ~ 1.57 m 구간만 지도가 되고
   바로 앞은 UNKNOWN이라는 것을 알고 쓴다. UNKNOWN을 자유공간으로 바꾸지
   않으므로 안전 측면에서 틀린 결과는 아니다.

FOV·최소거리 기본값은 **예시**다. 반드시 실제 센서 데이터시트 값으로 바꿔라.

---

## 1. 카메라만 먼저 띄운다

차체 bringup을 통째로 실행하지 마라. 카메라만 독립적으로 켠다.

```bash
source /opt/ros/<배포판>/setup.bash
source ~/rescue_ugv_ws/install/setup.bash

# 자기 유닛에 맞는 launch를 고를 것 (LIMO Pro의 모델은 UNKNOWN)
ros2 launch astra_camera dabai.launch.py
# 후보: dabai.launch.py / dabai_pro.launch.py / dabai_dcw.launch.py
#       dabai_dw.launch.py / astra_mini.launch.py
```

## 2. 사전 점검 (읽기 전용)

```bash
ros2 run capstone_bringup limo_camera_check.py
```

이 도구는 아무것도 실행/발행하지 않고 다음을 확인한다.

| 점검 | 왜 |
|---|---|
| Depth / CameraInfo publisher 존재와 **QoS** | 드라이버가 둘 다 BEST_EFFORT로 발행한다. RELIABLE 구독자는 **매칭 자체가 안 된다** |
| Depth 수신율, 해상도, `encoding`, `step` | `16UC1`=mm, `32FC1`=m. 그 외는 거부된다 |
| CameraInfo `fx/fy/cx/cy`, `K` vs `P` | 없으면 초점거리를 지어내지 않고 전부 버린다 |
| CameraInfo 해상도 == Depth 해상도 | raw depth와 RGB-aligned depth의 CameraInfo 혼용 사고 |
| Depth와 CameraInfo의 `frame_id` 일치 | `depth_align` 설정에 따라 달라진다 (아래 참고) |
| `base_link` ← depth optical frame TF | 없으면 프레임이 전부 버려진다 |
| `odom` ← `base_link` TF | 없으면 누적 불가, 단일 프레임으로만 동작 |

`FAIL`이 하나라도 있으면 그것부터 해결하라. 지도가 비어 있는 원인은
거의 항상 이 목록 안에 있다.

### 벤더 드라이버에서 확인된 사실

| 항목 | 값 | 근거 |
|---|---|---|
| Depth encoding | `16UC1` (**밀리미터**) | `ob_camera_node.cpp:229` |
| Depth 토픽 | `/camera/depth/image_raw` | `ob_camera_node.cpp:301` + namespace `camera` |
| CameraInfo 토픽 | `/camera/depth/camera_info` | `ob_camera_node.cpp:304` |
| Depth QoS | BEST_EFFORT (`rmw_qos_profile_sensor_data`) | `ob_camera_node.cpp:303` |
| **CameraInfo QoS** | **BEST_EFFORT** (`QoS{1}.best_effort()`) | `ob_camera_node.cpp:306` |
| optical frame | `<camera_name>_<stream>_optical_frame` | `ob_camera_node.cpp:253` |
| Depth 해상도 | 640 × 400 @ 30 (dabai 기준) | `params/dabai_params.yaml` |
| `depth_align` | **true** (dabai 기본값) | `params/dabai_params.yaml` |
| `publish_tf` | **False** (기본값) | `params/dabai_params.yaml` |

두 가지 함정에 주의하라.

- **`depth_align: true`이면 Depth 이미지와 그 CameraInfo의 `frame_id`가
  컬러 optical frame으로 바뀐다** (`ob_camera_node.cpp:445`). 장착 TF의
  `child_frame`을 실제로 찍히는 frame에 맞춰야 한다. 확인:
  ```bash
  ros2 topic echo /camera/depth/image_raw --field header --once
  ```
- **`publish_tf: False`이므로 드라이버는 TF를 발행하지 않는다.** URDF가
  카메라 링크를 포함하지 않는다면 `publish_mount_tf:=true`로 우리가
  발행해야 한다. 반대로 `robot_state_publisher`가 이미 발행 중이면
  **반드시 false로 두어라.** 한 TF edge에 publisher가 둘이면 트리가 망가진다.

또 하나: 이 드라이버는 이미지 timestamp를 `node_->now()`로 찍는다
(`ob_camera_node.cpp:434`). 하드웨어 촬영 시각이 아니라 **수신 시각**이므로,
로봇이 빠르게 움직일 때 TF 정합 오차가 생긴다. 이번 검증은 **정지 상태**로 한다.

## 3. 지형 지도 실행

```bash
ros2 launch capstone_bringup limo_astra_terrain.launch.py rviz:=true

# 드라이버가 TF를 안 내주고 URDF에도 카메라가 없다면
ros2 launch capstone_bringup limo_astra_terrain.launch.py \
    rviz:=true publish_mount_tf:=true

# 카메라까지 여기서 함께 켜려면
ros2 launch capstone_bringup limo_astra_terrain.launch.py \
    start_camera:=true camera_launch:=dabai.launch.py rviz:=true
```

설정은 `capstone_terrain/config/device_limo_astra.yaml`에서 바꾼다.
`min_depth_m`은 반드시 **센서의 실제 최소 측정거리**로 올려라.

## 4. 결과 확인

```bash
# 무엇이 왜 안 되는지는 전부 여기에 나온다
ros2 topic echo /terrain/diagnostics --once

# 갱신율
ros2 topic hz /terrain/traversability
```

진단에서 특히 볼 것:

| key | 정상값 |
|---|---|
| `last_status` | `OK` |
| `camera_info_source` | `CameraInfo.P` 또는 `CameraInfo.K` |
| `depth_camerainfo_frame_match` | `ok` |
| `valid_point_ratio` | 0보다 충분히 큼. 0에 가까우면 유효거리 밖 |
| `tf_failures` | 0 |
| `cells_observed` | 0보다 큼 |
| `mount_calibration` | 실측 전까지는 `UNCALIBRATED` |

RViz에서 `ElevationCloud`의 **Channel Name**을 `z`로 두고
Max Intensity를 물체 높이에 맞추면 높이가 색으로 보인다.

## 5. 첫 물리 검증 (차체를 움직이지 말 것)

1. 평평한 바닥에 로봇을 세우고, 위 절차로 지도를 띄운다.
2. **높이를 정확히 잰 물체**(예: 5 cm / 10 cm 블록)를 관측 가능 구간
   (0단계에서 계산한 거리)에 놓는다. 최소 측정거리보다 가까이 두면 안 보인다.
3. `/terrain/elevation_cloud`의 `z`를 실측 높이와 비교한다.
   → 단위(mm/m), 부호, 장착각 오차가 여기서 전부 드러난다.
4. 물체를 치우고 평지만 남겼을 때 높이가 0 근처인지, 경사가 0 근처인지 본다.
5. 사각지대 시작 거리와 실제로 보이는 최대 거리를 **자로 재서** 0단계
   계산값과 비교한다.

## 6. 이 단계에서 확정되지 않는 것

- `body_translation_{x,y,z}` (base_link 원점 → 카메라)를 실측하기 전까지
  `calibration_validated: false`이고 진단은 `UNCALIBRATED`로 남는다.
- footprint·최저 지상고 미실측이므로 `/terrain/traversability`는 셀 단위
  기하 결과이지 통과 가능 판정이 아니다.
- 임계값(경사 20°, 단차 0.04 m)은 합성 테스트용이며 LIMO Pro 주행 한계가 아니다.
- 이번 구현은 모터 제어에 연결되어 있지 않다.
