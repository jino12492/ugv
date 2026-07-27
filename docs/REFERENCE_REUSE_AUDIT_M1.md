# M1 참고 코드 재사용 감사 보고서 (REFERENCE_REUSE_AUDIT_M1)

## 1. 개요
- **참고 저장소**: `https://github.com/WeGo-Robotics/limo_pro`
- **Commit SHA**: `7ef355cd515e806b26f498d38bfe2abe4f3a9728`
- **목적**: M1 기능(사람 추종 및 위치 기반 기록)을 위한 기존 로직 재사용 판별.

## 2. 모듈별 재사용 판별표

| 기능 | 참고 파일 | 기존 동작 | 결정 | 수정 내용 | 테스트 결과 |
|---|---|---|---|---|---|
| **기본 구동 (센서 포함)** | `wego/launch/teleop_launch.py` | LIMO Base, Astra RGB-D, YDLiDAR, 로봇 상태(TF) 퍼블리시 통합 실행 | 그대로 사용 | (향후 실물 환경) 기존 launch 활용, 시뮬레이션용으로는 `limo_car` gazebo 런치 사용 예정. | N/A |
| **카메라** | `ros2_astra_camera` | Astra Dabai 카메라 연동 | 그대로 사용 | 파라미터는 동일하게 사용, 시뮬레이션에선 Gazebo Camera 플러그인 토픽 활용. | N/A |
| **LiDAR** | `ydlidar_ros2_driver` | YDLiDAR 구동 및 `/scan` 퍼블리시 | 그대로 사용 | 기존 구동 로직 그대로 적용 | N/A |
| **EKF** | `robot_localization` (`limo_ekf_launch.py`) | odom 및 IMU 데이터 기반 필터링 후 `/odometry/filtered` 출력 | 그대로 사용 | `map -> odom -> base_link` TF 트리 유지 및 재사용 | N/A |
| **SLAM** | `wego/launch/cartographer_launch.py` | Cartographer 노드 실행 및 `/map` 생성 | 그대로 사용 | M1 단독 위치 추정 평가를 위한 기준선으로 재사용 | N/A |
| **Localization** | `wego_2d_nav/launch/localization_launch.py` | AMCL 및 map_server를 이용한 위치 추정 (`/tf` 생성) | 그대로 사용 | 파라미터와 맵 파일만 변경하여 사용. | N/A |
| **장애물 정지** | `limo_ros2_application/limo_e_stop.py` | 하드코딩된 Bounding Box 안의 LiDAR 포인트를 스캔하여 `/e_stop` 출력 | 수정 재사용 | 1) 하드코딩 영역 파라미터화(로봇 폭, 안전 여유 포함) 2) hysteresis 로직(재출발 지연) 추가 3) M1 제어 노드에 통합 | N/A |
| **속도 제어 및 추종** | `limo_ros2_application/limo_control.py` | 단순 P 제어로 `/cmd_vel` 직접 퍼블리시, 고정 직진 속도 | 신규 구현 | 1) M1 전용 `/m1/cmd_vel` 출력으로 분리 2) 사람 위치/거리 비례 제어 로직 구현 3) 타임아웃 및 안전 확인 연동 | N/A |

## 3. 결론 및 진행 방향
- **비전 추종 제어**: `limo_control.py`는 그대로 사용하기 어려워 아키텍처 재설계 및 신규 구현 (`limo_follower` 노드 개발).
- **장애물 회피(긴급 정지)**: 기존 `limo_e_stop.py`의 아이디어를 기반으로 파라미터화된 재사용(수정)을 진행.
- **센서/SLAM/위치추정**: 기존 참고 저장소 구성을 최대한 보존하고(그대로 사용), 시뮬레이터(Gazebo) 환경과 실기(Real) 환경의 Launch 파일을 분리하여 관리.
