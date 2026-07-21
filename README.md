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
