# LIMO Pro 이식 가이드 (추후 작업용)

이 문서는 지금 당장 실행하기 위한 절차가 아니라, **나중에 실제 LIMO Pro 로봇에 이식할 때** 따라야 할 절차를 정리한 것이다.

## 0. 전제 — 이번 세션에서 한 일과 하지 않은 일

- 이번 작업에서 **로봇에 아무것도 배포하지 않았고, 로봇을 구동하지도 않았다.**
- 로봇에 물리적으로 접속하지 않았다. 다만 LIMO Pro의 온보드 컴퓨터가 **NVIDIA Jetson Orin Nano**라는 사실은 확인되어, CPU 아키텍처는 **arm64(aarch64)**로 확정되었다. JetPack 버전(이에 따라 Ubuntu 20.04/22.04가 결정됨), 실제 활성 ROS 배포판, 카메라 사양, TF 구성 등은 여전히 `UNKNOWN`이다. 자세한 내용은 `docs/environment_report.md` 7절 참고.
- 아래 절차는 개발 호스트(Jazzy)에서 만든 코드를 **소스 형태로** 로봇에 옮기고, 로봇 위에서 다시 빌드하는 것을 전제로 한다.

## 1. 이식 방식: 무엇을 옮기고 무엇을 옮기지 않는가

| 옮기는 것 | 옮기지 않는 것 |
|---|---|
| `src/` 아래 소스 코드 (`.cpp`, `.hpp`, `.py`) | `build/` (colcon 빌드 산출물) |
| `package.xml` (의존성 명세) | `install/` (colcon 설치 트리) |
| `CMakeLists.txt`, `setup.py`, `setup.cfg` | `log/` (colcon 로그) |
| `config/*.yaml` (파라미터 설정) | rosbag 파일 |
| `launch/*.py` | 학습된 가중치(weights) 파일 |
| `limo_pro.repos`, `README.md` 등 문서 | 노트북에서 생성된 바이너리/공유 라이브러리(.so) 일체 |

**핵심 원칙:** 노트북(x86_64, Ubuntu 24.04, Jazzy)에서 만든 바이너리는 로봇(arm64/aarch64, Jetson Orin Nano)의 아키텍처가 다르고 OS/ROS 배포판도 다를 수 있으므로 절대 그대로 복사하지 않는다. 반드시 로봇 위에서 소스로부터 다시 빌드한다.

권장 이식 방법 (README.md의 기존 절차와 동일한 패턴):

```bash
mkdir -p ~/rescue_ugv_ws/src
cd ~/rescue_ugv_ws/src
git clone https://github.com/jino12492/rescue-ugv-project.git
```

(또는 이미 로봇에 워크스페이스가 있다면 `git pull`로 소스만 갱신한다. `build/`, `install/`, `log/`는 `.gitignore`에 포함되어 있어 git으로 옮겨지지 않는다 — 실제로 저장소에 이 규칙이 있는지는 `cat .gitignore`로 재확인할 것.)

## 2. 로봇에서 먼저 확인할 것 (체크리스트)

로봇에 처음 접속했을 때, 아래 명령을 **순서대로** 실행하고 결과를 기록한다. 이 값들을 확인하기 전에는 아래 3절의 빌드나 5절의 설정을 진행하지 않는다.

| # | 확인 항목 | 명령 |
|---|---|---|
| 1 | OS 버전 | `cat /etc/os-release` |
| 2 | CPU 아키텍처 | `uname -m` (arm64/aarch64로 나올 것으로 예상 — Jetson Orin Nano는 이미 확인됨) |
| 2a | JetPack / L4T 버전 (Ubuntu 버전을 결정함) | `cat /etc/nv_tegra_release` |
| 2b | 코어 수 / CPU 모델 | `nproc ; lscpu` |
| 3 | 설치된 ROS 배포판 목록 | `ls /opt/ros` |
| 4 | 현재 활성 배포판 | `echo $ROS_DISTRO` |
| 5 | 현재 노출되는 토픽 목록 | `ros2 topic list` |
| 6 | depth 토픽의 실제 QoS | `ros2 topic info -v <depth topic>` |
| 7 | camera_info 내용 (해상도, K, D 등) | `ros2 topic echo <camera_info> --once` |
| 8 | TF 트리 전체 그림 | `ros2 run tf2_tools view_frames` |
| 9 | 정적 TF (카메라 마운트 포함) | `ros2 topic echo /tf_static --once` |

이 결과가 있어야 3절(어떤 ROS 배포판으로 소스할지)과 5절(`device_limo.yaml`)을 채울 수 있다. 참고: JetPack 5.x는 Ubuntu 20.04, JetPack 6.x는 Ubuntu 22.04에 대응한다. 이 저장소의 벤더 코드가 목표로 하는 ROS 2 Humble은 Ubuntu 22.04 기준이므로, JetPack 6.x가 설치되어 있어야 별도 조치 없이 맞아떨어진다 — 그러나 실제 설치된 JetPack 버전은 위 2a 명령으로 로봇에서 직접 확인하기 전까지 `UNKNOWN`이다.

## 3. 로봇에서 다시 빌드하기

**주의: 아래 명령의 `/opt/ros/<distro>`는 2절 4번(`echo $ROS_DISTRO`)에서 실제로 확인된 배포판 이름으로 바꿔야 한다.** 노트북은 Jazzy이지만, 로봇(Jetson Orin Nano, arm64로 확인됨)에 실제로 활성화된 ROS 배포판은 README.md 상으로는 Humble일 가능성이 문서화되어 있을 뿐 실제로는 UNKNOWN이므로, 반드시 로봇에서 직접 확인한 값을 쓴다.

```bash
cd ~/rescue_ugv_ws

# 1) underlay: 로봇에 설치된 ROS 배포판을 먼저 source
source /opt/ros/<robot의 실제 ROS_DISTRO>/setup.bash

# 2) 의존성 설치 (vcs로 벤더 저장소를 받아온 뒤)
cd src && vcs import . < rescue-ugv-project/limo_pro.repos && cd ..
rosdep install --from-paths src --ignore-src -r -y

# 3) 새로 추가된 패키지만 선택 빌드 (벤더 코드는 건드리지 않음)
colcon build --symlink-install --packages-select capstone_terrain capstone_bringup

# 4) overlay: 방금 빌드한 install 트리를 source
source install/setup.bash
```

`--packages-select capstone_terrain capstone_bringup`을 쓰는 이유: `src/limo_ros2`, `src/limo_capstone` 같은 기존 벤더/M1 코드를 다시 빌드하지 않고 그대로 둔다. 사람 탐지가 필요하면 `capstone_people`을 목록에 추가한다.

## 4. `publish_mount_tf`는 로봇에서 기본 false로 유지

로봇에 `robot_state_publisher`가 이미 URDF 기반으로 카메라 마운트 TF를 발행하고 있다면, `capstone_terrain`이 별도로 같은 TF 엣지를 다시 발행해서는 안 된다. 같은 프레임 쌍에 대해 두 개의 퍼블리셔가 존재하면 TF 트리가 충돌하며 망가진다. 따라서 `publish_mount_tf`(또는 이에 대응하는 파라미터)는 로봇에서 **기본값 false**로 유지하고, `robot_state_publisher`가 실제로 이 TF를 발행하지 않는 것이 확인된 예외적인 경우에만 true로 바꾼다.

## 5. `src/capstone_terrain/config/device_limo.yaml` 채우기

이 파일은 현재 `UNKNOWN_SET_ME` 플레이스홀더와 미검증 기본값으로 채워진 **템플릿**이다. `src/capstone_bringup/launch/limo_onboard.launch.py`는 이 파일 안에 `UNKNOWN_SET_ME` 문자열이 하나라도 남아 있으면 실행을 **거부(ABORT)**하도록 되어 있다 (`if 'UNKNOWN_SET_ME' in body:` 검사). 즉, 아래 항목을 전부 실측하지 않으면 이 launch는 아예 뜨지 않는다.

| 필드 | 의미 | 채우는 방법 |
|---|---|---|
| `depth_topic` | 실제 depth 이미지 토픽 이름 | 2절 5번(`ros2 topic list`)에서 depth 이미지에 해당하는 토픽 확인. 저장소가 `ros2_astra_camera`를 vendor하고 있어 `/camera/...` 계열일 가능성이 높지만 **미검증**이므로 반드시 로봇에서 직접 확인 |
| `camera_info_topic` | 카메라 내부 파라미터 토픽 | 위와 동일한 방법. 보통 depth 토픽과 같은 네임스페이스 |
| `pointcloud_topic` | 포인트클라우드 토픽(사용 시) | 위와 동일 |
| `input_qos` | depth/camera_info 퍼블리셔가 실제로 쓰는 QoS 프로파일 | 2절 6번(`ros2 topic info -v <depth topic>`)의 출력에서 Reliability/Durability/History를 그대로 맞춰야 한다. 임의로 "sensor"나 "default"를 짐작해서 넣지 않는다 |
| `map_frame` | 맵/오도메트리 기준 프레임 | 2절 8~9번(`view_frames`, `/tf_static`)으로 실제 오도메트리 프레임 이름을 확인. `odom`이라고 가정하지 말 것 |
| `robot_frame` | 로봇 base 프레임 | 위와 동일. `base_link`가 실제로 쓰이는지 TF 트리에서 확인 |
| `mount_down_angle_deg` | 카메라 하방 장착 각도 | 사용자가 제공한 값(30.0도)이 있으나, URDF 또는 실측(각도계)으로 재확인 필요 |
| `lens_height_above_ground_m` | **바닥 → 렌즈** 높이 (0.20 m로 제공됨) | 줄자로 바닥면부터 렌즈까지 직접 측정 |
| `body_translation_z` | **base_link 원점 → 카메라** 변환의 z 성분 | URDF/TF에서 `base_link`→카메라 프레임의 변환을 확인. **`lens_height_above_ground_m`과는 서로 다른 기준점을 갖는 별개의 값이므로 절대 혼동하지 않는다** (하나는 바닥 기준, 하나는 base_link 원점 기준) |
| `body_translation_x`, `body_translation_y` | base_link 원점 대비 카메라의 전후/좌우 오프셋 | 위와 동일하게 URDF/TF에서 확인 |
| `body_translation_calibrated`, `calibration_validated` | 위 마운트 값들이 실측/검증되었는지 여부 플래그 | 실측을 마치기 전까지 `false` 유지 |
| `terrain.inflation_radius_m` | 장애물 팽창 반경 | 6절 참고 — 로봇 풋프린트 실측 후 결정 |
| `terrain.footprint_validated` | 풋프린트 검증 여부 | 6절 참고 |
| `min_depth_m`, `max_depth_m` | 카메라의 유효 depth 범위 | 장착된 카메라(예: Astra 계열)의 실제 유효 거리 스펙 및 실측으로 확인. 현재 값(0.10~4.00 m)은 일반적인 Astra 스펙을 참고한 잠정값일 뿐 이 유닛에서 측정된 값이 아님 |

## 6. 실측이 필요한 안전 관련 값

다음 값들은 현재 **합성(synthetic) 테스트를 통과시키기 위한 값**이며, 실제 LIMO Pro 하드웨어에서 측정된 값이 아니다. 로봇 위에서 주행 관련 기능을 켜기 전에 반드시 실측해야 한다.

| 값 | 현재 상태 | 실측 방법 |
|---|---|---|
| LIMO Pro footprint(차체 폭/길이) | 미확인 | 줄자 실측 또는 제조사 스펙시트 대조 |
| 최저 지상고 (ground clearance) | 미확인 | 줄자 실측 |
| 등판 가능 최대 경사각 | 미확인 | 실제 경사로에서 단계적 시험 주행 (사람이 항상 대기, 뒤집힘/미끄러짐 방지 조치 후) |
| 등판 가능 최대 단차 높이 | 미확인 | 실제 단차에서 단계적 시험 주행 |
| → `terrain.inflation_radius_m` | 잠정값(0.0), 검증 안 됨 | 위 footprint 실측치로부터 산출 |
| → `terrain.footprint_validated` | `false` | 위 항목들이 모두 실측 완료된 후에만 `true`로 변경 |
| → `max_slope_deg`, `max_step_m` (traversability 파라미터) | 합성 테스트용 잠정값 | 위 등판/단차 실측치를 바탕으로 안전 마진을 두고 설정 |

이 값들을 실측 없이 그대로 로봇에 적용하면, 로봇이 실제로 오를 수 없는 지형을 "주행 가능"으로 잘못 판단하거나 반대로 안전한 지형을 과도하게 회피할 수 있다.

## 7. 배포 전 수동 점검 목록

- [ ] 로봇에서 아래 명령으로 CPU 아키텍처(이미 arm64로 확인됨), JetPack/Ubuntu 버전, 코어 수, ROS 배포판을 재확인하고 기록했다.
  ```bash
  uname -m                      # expect aarch64
  cat /etc/nv_tegra_release     # JetPack / L4T 버전
  cat /etc/os-release            # Ubuntu 버전
  nproc ; lscpu                 # 코어 수와 모델
  echo $ROS_DISTRO ; ls /opt/ros
  ```
- [ ] 2절 체크리스트 9개 항목을 로봇에서 전부 실행하고 결과를 기록했다.
- [ ] `device_limo.yaml`의 모든 `UNKNOWN_SET_ME`를 실측값으로 채웠다.
- [ ] `input_qos`가 실제 퍼블리셔 QoS와 일치함을 `ros2 topic info -v`로 재확인했다.
- [ ] `lens_height_above_ground_m`과 `body_translation_z`를 서로 다른 값으로 각각 실측해 넣었다 (하나로 퉁치지 않았다).
- [ ] `robot_state_publisher`가 카메라 마운트 TF를 이미 발행하는지 확인했고, 그렇다면 `publish_mount_tf`를 false로 유지했다.
- [ ] `terrain.footprint_validated`를 true로 바꾸기 전에 6절의 실측을 모두 마쳤다.
- [ ] 사람 추종/조향 노드를 붙이기 전에, README.md의 안내대로 `/cmd_vel` 발행자가 한 개만 존재하는 상태에서 차체 드라이버 단독 동작을 먼저 확인했다.
- [ ] `colcon build --packages-select capstone_terrain capstone_bringup`이 로봇의 실제 ROS 배포판에서 에러 없이 끝났다 (Humble 컨테이너에서의 성공은 이것의 대체 증거가 될 수 없다 — 8절 참고).

## 8. 되돌리는 방법 (rollback)

이번 세션에서 기존 패키지(`src/limo_ros2`, `src/limo_capstone`)는 **일체 수정하지 않았고**, 새 패키지(`src/capstone_terrain`, `src/capstone_bringup`, `src/capstone_people`)만 **추가**했다. 따라서 문제가 생겼을 때의 원상복구는 단순하다.

```bash
# 로봇의 overlay 워크스페이스에서 새 패키지 빌드 산출물만 제거
cd ~/rescue_ugv_ws
rm -rf build install log
colcon build --symlink-install --packages-up-to limo_base   # 기존 벤더 패키지만 재빌드
```

새 패키지 소스 자체를 워크스페이스에서 제거하고 싶다면 `src/capstone_terrain`, `src/capstone_bringup`, `src/capstone_people` 디렉터리만 삭제하면 되고, 이는 `src/limo_ros2`/`src/limo_capstone` 기존 코드나 차체 드라이버 동작에 영향을 주지 않는다.

## 9. 아키텍처 이식 위험 점검 결과

새로 추가한 코드(`capstone_terrain`, `capstone_bringup`, `capstone_people`)를 검토한 결과:

- C++ 쪽(`capstone_terrain`)은 순수 C++17 + Eigen + 표준 ROS 2 메시지 타입(`sensor_msgs`, `nav_msgs`, `geometry_msgs`, `visualization_msgs`, `diagnostic_msgs`, `tf2`/`tf2_ros`/`tf2_eigen`)만 사용한다.
- x86_64 전용 프리컴파일 바이너리, 하드코딩된 절대 경로, GPU/CUDA 의존성은 발견되지 않았다.
- Python 쪽(`capstone_people`)은 표준 라이브러리와 numpy만 사용하는 것으로 확인된다 (탐지 백엔드는 기본 비활성화 상태).
- 이 구성 자체는 아키텍처 중립적으로 보이며, 별도 크로스컴파일 없이 소스에서 다시 빌드하는 방식(3절)으로 이식 가능할 것으로 예상된다.

**대상 아키텍처는 이제 arm64로 확인되었다** — LIMO Pro의 온보드 컴퓨터가 NVIDIA Jetson Orin Nano이기 때문이다(더 이상 UNKNOWN이 아니다). 이것이 의미하는 바는: 위에서 검토한 대로 코드가 순수 C++17 + Eigen + 표준 ROS 2 메시지로만 구성되어 있고 x86 전용 바이너리, wheel, 절대 경로가 없으므로, 로봇 위에서 소스로부터 다시 빌드하는 것(3절)이 예상되는 정상 경로라는 것이다.

**다만 이는 코드 검토에 기반한 예상일 뿐, arm64 상에서의 실제 빌드는 이번 세션에서 단 한 번도 수행되지 않았고 여전히 미검증이다.** 이 저장소의 x86_64 Humble 컨테이너(`docs/environment_report.md` 4절)는 **ROS 2 Humble API 호환성만** 검증하며, arm64 호환성은 전혀 검증하지 않는다. arm64용 테스트 컨테이너를 별도로 만들려면 arm64 베이스 이미지를 새로 내려받아야 하는데, 이번 세션에서는 사용자가 모바일 핫스팟(종량제 회선)을 쓰고 있어 의도적으로 내려받지 않았다. 로봇에서 3절의 빌드 절차를 실제로 실행해 통과하는 것을 최종 확인으로 삼아야 한다.
