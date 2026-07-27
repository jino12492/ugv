# ENVIRONMENT_REPORT: LIMO Pro 개발 환경 조사 보고서

이 보고서는 현재 LIMO Pro 로봇 플랫폼의 개발 환경 및 센서 구성을 조사하고 분석한 결과입니다. 실제 로봇 구동 전에 각 사양과 토픽 명세를 확인하기 위해 작성되었습니다.

## 1. 운영체제 및 하드웨어 구성 (추정 및 실기기 확인 필요)

LIMO Pro 플랫폼의 기본 물리 사양과 운영체제 환경은 다음과 같습니다. 실기기 실행 시 터미널 명령을 통해 추가 검증이 필요합니다.

*   **OS**: Ubuntu Linux (일반적으로 LIMO Pro는 Ubuntu 20.04 LTS 또는 22.04 LTS 탑재)
*   **ROS 버전**: ROS 2 (워크스페이스 빌드 환경: `ament_python`, `colcon`)
*   **CPU/GPU**: NVIDIA Jetson 모듈 (Xavier NX 또는 Nano)
*   **카메라**: Orbbec Astra RGB-D 카메라
*   **LiDAR**: YDLIDAR 2D LiDAR (X2L 또는 유사 모델)
*   **IMU**: 내장형 IMU 센서
*   **모터 제어기**: AgileX LIMO Base 드라이버 (CAN/Serial 통신 기반)

---

## 2. ROS 2 워크스페이스 구조

현재 워크스페이스(`c:\Users\신진호\Downloads\limo_pro-main\limo_pro-main`) 하위에는 아래와 같은 패키지들이 구성되어 있습니다.

| 패키지명 | 유형 | 주요 역할 |
| :--- | :--- | :--- |
| `limo_ros2` | 메타/기본 | LIMO Pro 구동을 위한 베이스 제어기, URDF 로봇 모델링 및 메시지 정의 패키지 포함 |
| `limo_ros2_application` | 어플리케이션 | 차선 인식, 과속방지턱 감지, 사진 촬영, 정밀 제어 등 실습용 Python 노드 제공 |
| `wego` | 런치/설정 | SLAM(Cartographer), 키보드 조종(Teleop) 등의 런치 스크립트 제공 |
| `wego_2d_nav` | 내비게이션 | Nav2 패키지를 활용한 2D 자율 이동 설정 및 맵 파일 제공 |
| `wego_msgs` | 메시지/서비스 | Wego 어플리케이션 특화 커스텀 서비스(`Chalkak.srv` 등) 정의 |
| `ros2_astra_camera` | 드라이버 | Orbbec Astra RGB-D 카메라 드라이버 |
| `ydlidar_ros2_driver` | 드라이버 | YDLIDAR 2D LiDAR 드라이버 |
| `robot_localization` | 위치 추정 | EKF(확장 칼만 필터)를 기반으로 Odometry와 IMU 데이터를 융합하여 정밀 위치 추정 |

---

## 3. 센서 토픽 및 메시지 타입 명세

워크스페이스 내 소스 코드 분석을 바탕으로 파악한 LIMO Pro의 주요 토픽 구조는 다음과 같습니다.

### A. 이미지 및 비전 데이터 (Astra Camera)
*   **RGB 이미지 토픽**: `/camera/color/image_raw`
    *   **타입**: `sensor_msgs/msg/Image`
    *   **구독 노드**: `lets_take_a_picture`, `detect_line`
*   **Depth 이미지 토픽**: `/camera/depth/image_raw` (실기기 확인 요망)
    *   **타입**: `sensor_msgs/msg/Image` 또는 `sensor_msgs/msg/PointCloud2`

### B. 라이다 데이터 (YDLIDAR)
*   **스캔 데이터 토픽**: `/scan`
    *   **타입**: `sensor_msgs/msg/LaserScan`
    *   **구독 노드**: `limo_e_stop`
    *   **감지 범위**: 전방 충돌 감지 각도 및 거리 필터링에 이용됨

### C. 관성 데이터 및 위치 추정
*   **IMU 데이터 토픽**: `/imu` 또는 `/imu/data`
    *   **타입**: `sensor_msgs/msg/Imu`
    *   **구독 노드**: `detect_hump` (y축 각속도 `angular_velocity.y`를 감시하여 과속방지턱 감지)
*   **필터링된 위치 추정 토픽**: `/odometry/filtered`
    *   **타입**: `nav_msgs/msg/Odometry`
    *   **구독 노드**: `move_to_pose` (위치 피드백에 사용)

### D. 하드웨어 제어 명령
*   **차체 제어 토픽**: `/cmd_vel`
    *   **타입**: `geometry_msgs/msg/Twist`
    *   **발행 노드**: `limo_control`, `move_limo`, `move_to_pose`
    *   **구독 노드**: `limo_base` (실제 모터 제어로 연결)

---

## 4. 실기기 확인 예정 리스트 (TODO)

실제 LIMO Pro 로봇 전원을 인가한 후 아래의 사항을 터미널 명령을 통해 검증해야 합니다.

1.  **ROS 2 배포판 이름 확인** (`printenv ROS_DISTRO`)
2.  **활성 토픽 리스트 및 주파수 점검**
    *   `ros2 topic list`
    *   `ros2 topic hz /camera/color/image_raw`
    *   `ros2 topic hz /scan`
3.  **TF 트리 확인** (`ros2 run tf2_tools view_frames`)
    *   `base_link`, `odom`, `laser_link`, `camera_link` 프레임 매핑 상태 파악
4.  **카메라 캘리브레이션 정보 확인** (`/camera/color/camera_info`)
