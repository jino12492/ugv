# 개발 환경 조사 보고서

작성일: 2026-09-08
대상 저장소: `/home/a/UGV/rescue-ugv-project` (branch: `main`)

이 문서는 이번 작업 세션에서 "무엇을 실제로 확인했는지"와 "무엇이 아직 UNKNOWN인지"를 구분해서 기록한다.
확인되지 않은 항목은 절대 "확인됨"으로 적지 않고 `UNKNOWN`/`미확인`으로 명시한다.

## 1. 확인 방법 (실행한 명령)

아래 명령들을 노트북(개발 호스트)에서 직접 실행해 이 문서의 표를 채웠다. 로봇(LIMO Pro)에는 접속하지 않았다.

```bash
cat /etc/os-release
uname -m
ls /opt/ros
echo $ROS_DISTRO
python3 --version
source /opt/ros/humble/setup.bash && python3 -c "import rclpy"   # 실패 재현
docker images
docker build -f docker/humble.Dockerfile -t rescue-ugv/humble-dev:22.04 .
git log --oneline
git status
grep -n "url" .git/config
```

## 2. 노트북(개발 호스트) 환경

| 항목 | 값 |
|---|---|
| OS | Ubuntu 24.04.4 LTS (Noble Numbat) |
| CPU 아키텍처 | x86_64 |
| 커널 | 6.8.0-137-generic |
| 활성 ROS 배포판 (`$ROS_DISTRO`) | jazzy |
| `/opt/ros/jazzy` | 정상 설치 (share/ 하위 408개 패키지) |
| `/opt/ros/humble` | 디스크에 존재하나 **손상됨** (아래 3절 참고) |
| Python | 3.12.3 |
| colcon | 설치됨 |
| cmake | 3.28.3 |
| g++ | 설치됨 |
| docker | 29.8.0 |
| rosdep | PATH에서 미발견 (미설치) |

## 3. ROS 배포판 선택 근거: 왜 Jazzy에서 개발하고 Humble은 컨테이너로 가는가

- 노트북의 OS는 Ubuntu 24.04이며, 이 OS에 정식으로 대응되는 ROS 2 배포판은 Jazzy이다. `/opt/ros/jazzy`는 완전한 설치 상태이고 실제 활성 환경(`ROS_DISTRO=jazzy`)이다.
- `/opt/ros/humble`도 디스크에 남아있지만 **정상적으로 쓸 수 없는 상태**다:
  - `lib/python3.10` 레이아웃인데 호스트 Python은 3.12이다 (버전 불일치).
  - `rclcpp`가 없다.
  - 다음 명령을 실행하면 재현 가능한 실패가 발생한다.
    ```bash
    source /opt/ros/humble/setup.bash && python3 -c "import rclpy"
    ```
    ```
    ImportError: /opt/ros/jazzy/lib/libservice_msgs__rosidl_generator_c.so:
    undefined symbol: builtin_interfaces__msg__Time__get_type_description
    ```
    (Jazzy 라이브러리가 섞여 로드되면서 나는 오류로, `/opt/ros/humble`이 단독으로 쓸 수 있는 상태가 아님을 보여준다.)
- 반면 저장소의 LIMO Pro 차체 드라이버(`README.md`, `limo_pro.repos`가 가리키는 WeGo Robotics `limo_pro`)는 ROS 2 Humble / Ubuntu 22.04 기준으로 문서화되어 있다.
- 결론: **호스트에서의 일반 개발과 신규 패키지(`capstone_terrain` 등) 작업은 Jazzy에서 진행**하고, **Humble API 호환성 확인이 필요한 부분은 별도의 Docker 컨테이너**로 격리해 처리한다. 호스트의 `/opt/ros/humble`을 고치거나 sudo로 재설치하는 시도는 이번 작업 범위에 포함하지 않았다.

## 4. Humble 개발 컨테이너

| 항목 | 값 |
|---|---|
| Dockerfile | `docker/humble.Dockerfile` |
| 베이스 이미지 | `ros:humble-ros-base` (Ubuntu 22.04) |
| 빌드된 이미지 태그 | `rescue-ugv/humble-dev:22.04` |
| 이미지 크기 | 2.43GB |
| 빌드 결과 | 성공 |
| 헬퍼 스크립트 | `scripts/humble_container.sh {build\|test\|shell}` |

컨테이너에 설치되는 패키지: `build-essential`, `libeigen3-dev`, `python3-colcon-common-extensions`, `python3-pytest`, 그리고 `ros-humble-{tf2-ros, tf2-eigen, tf2-geometry-msgs, sensor-msgs, nav-msgs, visualization-msgs, diagnostic-msgs, vision-msgs, cv-bridge, grid-map-msgs, depth-image-proc, rviz2, tf2-tools}`.

동작 방식:
- 저장소 루트를 컨테이너의 `/ws`에 bind-mount(읽기/쓰기)한다.
- colcon 빌드/설치 산출물은 `COLCON_BUILD_BASE=/humble_build/build`, `COLCON_INSTALL_BASE=/humble_build/install`로 **컨테이너 내부 전용 경로**에 쓴다. 따라서 호스트의 Jazzy용 `build/`, `install/` 디렉터리는 전혀 건드리지 않는다.

**중요한 한계(반드시 인지할 것):** 이 이미지는 노트북과 동일한 **x86_64** 아키텍처로 빌드되었다. LIMO Pro의 온보드 컴퓨터는 NVIDIA Jetson Orin Nano로, CPU 아키텍처는 **arm64(aarch64)**로 확인되었다(x86_64 아님). 즉 이 x86_64 컨테이너에서의 빌드 성공은 **ROS 2 Humble API와의 호환성만** 증명하며, arm64에서의 빌드/실행 가능성에 대해서는 **전혀 증거가 되지 않는다**. arm64 빌드는 이번 세션에서 수행되지 않았다(미검증).

## 5. 미설치 의존성 (호스트)

| 패키지 | 상태 | 비고 |
|---|---|---|
| `ros-jazzy-depth-image-proc` | 미설치 | apt 후보 있음, 설치는 sudo 필요 → 이번 작업 범위 밖 |
| `ros-jazzy-grid-map-msgs` | 미설치 | apt 후보 있음, 설치는 sudo 필요 → 이번 작업 범위 밖 |
| `rosdep` | PATH에 없음 | 호스트에 미설치 상태로 확인됨 |

## 6. FastDEM 재사용 시도 결과 (미통합/보류)

- 저장소: `https://github.com/Ikhyeon-Cho/FastDEM` — 접근 가능했고, 검토를 위해 shallow clone만 수행했다.
- `ros2/package.xml`이 선언하는 의존성: `rclcpp`, `tf2_ros`, `tf2_eigen`, `sensor_msgs`, `grid_map_msgs`, `visualization_msgs`, `yaml-cpp`, 그리고 코어 패키지 `fastdem`(이 패키지는 다시 eigen, yaml-cpp, spdlog가 필요).
- **상태: 미통합(BLOCKED).**
  - (a) `grid_map_msgs`가 호스트에 없고, 설치하려면 sudo가 필요해 범위 밖.
  - (b) 업스트림 문서가 Ubuntu 22.04 / ROS 2 Humble 기준이며, 다른 ROS 2 배포판(Jazzy 포함)은 "확인되지 않음(unverified)"이라고 스스로 명시하고 있다.
- 빌드, 실행, 벤치마크 어느 것도 수행하지 않았다. 업스트림이 주장하는 성능 수치는 이 문서에 인용하지 않는다.
- 결과적으로 이번 세션에서는 FastDEM 대신 저장소 내부에 **자체적인 CPU 기반 elevation-grid baseline**을 `src/capstone_terrain`으로 새로 구현했다. FastDEM 재검토는 향후 과제(future work)로 남긴다.

### Humble 컨테이너가 실제로 잡아낸 이식 버그

이 컨테이너는 장식이 아니다. 첫 실행에서 Humble(GCC 11) 빌드가 실패했다.

```
traversability.hpp:91:3: error: 'size_t' does not name a type
elevation_map.cpp:65:17: error: 'index' was not declared in this scope
```

`<cstddef>`를 명시적으로 include하지 않아 GCC 13(Jazzy)에서는 간접 include로
우연히 통과하던 코드였다. 세 헤더에 `#include <cstddef>`를 추가해 해결했고,
현재 Jazzy와 Humble 양쪽에서 40개 테스트가 모두 통과한다. 상세 로그는
`docs/test_results.md` 참고.

**경계**: 이 이미지는 x86_64다. 이 통과는 **ROS 2 Humble API 호환성만** 증명하며,
LIMO Pro(NVIDIA Jetson Orin Nano, arm64/aarch64로 확인됨)에서의 실제 빌드는
여전히 미검증이다.

## 7. LIMO Pro 로봇: 확인된 것과 UNKNOWN

이번 세션에서 로봇에 물리적으로 접속하거나 로봇을 구동한 적이 없다. 다만 LIMO Pro의
온보드 컴퓨터가 **NVIDIA Jetson Orin Nano**라는 사실은 확인되었으며, 이로부터 CPU
아키텍처는 확정할 수 있다. 나머지 항목은 여전히 로봇 실물 접속 없이는 확인 불가능하다.

| 항목 | 상태 |
|---|---|
| CPU 아키텍처 | **확인됨 — arm64(aarch64)** (Jetson Orin Nano 탑재. x86_64 아님) |
| JetPack / L4T 버전, 그에 따른 Ubuntu 버전 | **UNKNOWN** — JetPack 5.x는 Ubuntu 20.04, 6.x는 Ubuntu 22.04를 의미하지만, 로봇에 어느 버전이 설치되어 있는지는 아래 명령으로 직접 확인해야 한다 |
| ROS 배포판 (`$ROS_DISTRO`) | **UNKNOWN** — 로봇에서 직접 확인 필요 |
| GPU | Jetson 내장 NVIDIA GPU(CUDA 사용 가능)가 존재하나, 본 프로젝트는 의도적으로 CPU-only로 유지하며 GPU/CUDA는 현재 사용하지 않는다 |
| RGB-D 카메라 모델, depth 인코딩, 유효 거리 범위 | **UNKNOWN** |
| 실제 토픽 이름 (depth, camera_info 등) | **UNKNOWN** |
| CameraInfo 내용 | **UNKNOWN** |
| TF 프레임 구성 | **UNKNOWN** |
| 토픽 QoS | **UNKNOWN** |

로봇에서 나머지 항목(JetPack/Ubuntu 버전, ROS 배포판 등)을 확인하려면 다음 명령을
로봇에서 직접 실행한다:

```bash
uname -m                      # arm64/aarch64 예상 (이미 확인됨)
cat /etc/nv_tegra_release     # JetPack / L4T 버전
cat /etc/os-release            # Ubuntu 버전
nproc ; lscpu                 # 코어 수, 모델
echo $ROS_DISTRO ; ls /opt/ros
```

참고: 저장소 `README.md`는 WeGo Robotics 차체 드라이버에 대해 ROS 2 Humble / Ubuntu 22.04 기반 작업 절차를 문서화하고 있다. 이는 **문서상의 기술 스택 주장**일 뿐이며, 로봇 실물에서 측정하거나 검증한 사실이 아니다. Ubuntu 22.04는 JetPack 6.x에 대응하므로, 로봇에 JetPack 6.x가 설치되어 있다면 이 문서 주장과 일치하지만, 실제 설치 버전은 여전히 로봇에서 확인해야 한다.

## 8. 저장소 구조와 보존된 기존 작업

| 경로 | 상태 | 설명 |
|---|---|---|
| `src/limo_ros2` | **수정하지 않음** | WeGo Robotics 벤더 코드 |
| `src/limo_capstone` | **수정하지 않음** | 이전 M1 단계 노드 |
| `src/capstone_terrain` | 신규 추가 | ament_cmake, C++17 + Eigen. Elevation map 및 traversability 파이프라인 |
| `src/capstone_bringup` | 신규 추가 | ament_cmake. launch, rviz, 통합 테스트 |
| `src/capstone_people` | 신규 추가 | ament_python. 선택적 사람 탐지 노드 (탐지 기본값 **비활성화**) |
| `docker/humble.Dockerfile`, `scripts/humble_container.sh` | 신규 추가 | Humble 개발/테스트용 컨테이너 |

작업 시작 전 `git status`는 clean 이었고, 이번 세션에서 추가된 파일은 모두 신규 untracked 파일이다 (기존 커밋 이력 `118a5eb`, `620a538`, `b7f2178`, `3ef9ced`은 변경하지 않음).

## 9. 보안 경고

`.git/config`의 `origin` 리모트 URL에 GitHub Personal Access Token이 **평문으로 포함**되어 있는 것을 확인했다 (`grep -n "url" .git/config`로 확인, 토큰 값 자체는 이 문서에 기록하지 않음).

**필요 조치:**
1. 해당 토큰을 GitHub 설정에서 즉시 폐기(revoke)하고 새 토큰으로 교체한다.
2. `origin` 리모트 URL을 자격증명이 포함되지 않은 형태로 재설정한다. 예:
   ```bash
   git remote set-url origin https://github.com/jino12492/rescue-ugv-project.git
   ```
   이후 인증은 SSH 키, GitHub CLI(`gh auth login`), 또는 credential helper 등 `.git/config`에 평문으로 남지 않는 방식을 사용한다.
3. 저장소를 이미 공유했거나 push한 적이 있다면, git 히스토리 어딘가에도 토큰이 남아있지 않은지 별도로 점검한다 (이번 세션에서는 점검하지 않았다 — 미확인).


## 워크스페이스 구조 (혼동하기 쉬움)

`/home/a/UGV` 아래에 **벤더 트리 사본이 두 개** 있고, 캡스톤 저장소는 그와
별개다.

| 경로 | 내용 | git |
|---|---|---|
| `/home/a/UGV/rescue-ugv-project/` | **캡스톤 워크스페이스**. capstone_terrain, capstone_bringup, capstone_people, limo_capstone, limo_ros2(limo_base/limo_msgs/limo_description/limo_car) | ✅ git 저장소 |
| `/home/a/UGV/src/` | WeGo 벤더 트리 사본 1: limo_ros2, limo_ros2_application, robot_localization, ros2_astra_camera, wego, wego_2d_nav, wego_msgs, ydlidar_ros2_driver | ❌ |
| `/home/a/UGV/limo_pro/` | 같은 벤더 트리 사본 2 | ❌ |

⚠️ **`/home/a/UGV`에서 `colcon build`를 돌리지 마라.** 세 트리를 모두 스캔해서
`astra_camera`, `limo_base`, `limo_description` 등이 **중복 패키지**로 잡힌다.
캡스톤 빌드는 반드시 `/home/a/UGV/rescue-ugv-project`에서 한다.

`astra_camera`는 **캡스톤 저장소 안에 없다.** 로봇에 이식할 때는 로봇 자체
워크스페이스의 드라이버를 쓰거나, `vcs`로 별도 가져와야 한다.

## 벤더 패키지의 Jazzy 빌드 실측

산출물을 격리하고(`--build-base`/`--install-base`를 임시 경로로) 실제로 빌드해
확인한 결과다.

| 패키지 | 위치 | Jazzy 빌드 | 원인 / 대안 |
|---|---|---|---|
| `limo_msgs` | 캡스톤 | **OK** | |
| `limo_base` | 캡스톤 | **OK** | 이번에 실행은 하지 않음 |
| `limo_description` | 캡스톤 | **OK** | TF 실측에 실제로 사용 |
| `astra_camera_msgs` | 옆 | **OK** | |
| `wego_msgs` | 옆 | **OK** | |
| `astra_camera` | 옆 | **FAIL** | `camera_info_manager` 미설치. **게다가 package.xml에 선언돼 있지 않아 `rosdep install`로도 안 잡힌다** (벤더 버그). `image_publisher`도 없음 |
| `ydlidar_ros2_driver` | 옆 | **FAIL** | 외부 SDK `ydlidar_sdk` 없음. upstream에서 따로 빌드·설치해야 함 |
| `robot_localization` | 옆 | **FAIL** | `yaml_cpp_vendor` 링크 방식이 Jazzy에서 바뀌어 `YAML::...` undefined reference. **빌드할 필요 없음** — 아래 참고 |

### robot_localization은 소스를 빌드하지 마라

`ros-jazzy-robot-localization` **3.8.3이 이미 설치돼 있고 정상 동작한다.**
`ekf_node`를 최소 파라미터로 10초간 띄워 오류 없이 실행·종료되는 것을 확인했다.
옆 워크스페이스의 벤더 사본은 Humble 시절 코드라 Jazzy에서 링크에 실패한다.

```bash
ros2 run robot_localization ekf_node --ros-args --params-file <your_ekf.yaml>
```

### 미설치 의존성 설치 스크립트

`scripts/install_optional_deps.sh`에 정리해 두었다. **이번에 실행하지 않았다.**
캡스톤 패키지들은 이 중 어느 것도 필요로 하지 않는다.

