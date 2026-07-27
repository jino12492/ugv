# M1 전용 지침: 사람 추종 및 추종 경로 기록 연동 (PRD)

## 1. 개요 및 목표
- 평탄한 환경에서 RGB-D 카메라(또는 시뮬레이션 카메라) 영상을 통해 지정된 사람을 검출하고 추적.
- 사람과 일정 거리를 유지하도록 LIMO 로봇의 속도를 제어.
- 로봇의 위치(Localization) 정보를 기반으로 M4가 제공할 경로 기록 어댑터를 통해 추종 경로(로봇의 이동 경로)를 기록.

## 2. 주요 기능 및 요구 사항

### 2.1 사람 검출 및 추적 (`limo_perception`)
- **입력**: RGB 영상(`/camera/color/image_raw`), Depth 영상(`/camera/depth/image_raw` 혹은 가상 토픽)
- **로직**:
  - 경량 사람 검출 모델(YOLO) 사용.
  - Bounding Box 중앙 영역의 유효 Depth median 사용 (NaN, Inf, 0 제거).
  - 타임아웃 로직 적용(일정 시간 객체 미검출 시 상태 갱신).
- **출력**: 
  - 목표물의 2D/3D 위치: `/m1/person_target`
  - 현재 인식 상태: `/m1/status`

### 2.2 추종 제어 (`limo_follower`)
- **입력**: 목표물 정보(`/m1/person_target`)
- **로직**:
  - 방향 제어: 목표가 좌/우에 있으면 회전.
  - 거리 제어: 목표가 멀면 전진, 가까우면 정지. 가속도 제한(가감속 완화) 적용.
  - 안전 제어: 목표 소실(타임아웃), 카메라 데이터 단절, 장애물 감지(긴급 정지) 시 즉시 정지.
- **출력**: 모터 제어 명령: `/m1/cmd_vel`

### 2.3 안전 및 비상 정지 (`limo_obstacle_avoidance`)
- **입력**: 2D LiDAR 스캔(`/scan`)
- **로직**:
  - 전방 사각형 영역 내 객체 유무 파악(파라미터화).
  - 정지 및 재출발 hysteresis 적용(잠깐의 노이즈 무시).
- **출력**: 비상 정지 신호 또는 `/m1/cmd_vel` 우선 제어 중재.

### 2.4 추종 경로 기록 연동 (Adapter)
- 사람을 추종하는 동안의 로봇 경로를 M4 공식 인터페이스를 호출하여 기록.
- **의존 토픽**: `/localization/pose` (Frame: `map`)
- **연동 흐름**:
  - 추종 시작 $\rightarrow$ `route recording start` 요청
  - 추종 종료 $\rightarrow$ `route recording stop` 및 저장 요청

## 3. 인터페이스 명세서

### 3.1 M1 내부 발행 토픽
- `/m1/cmd_vel` (geometry_msgs/Twist)
- `/m1/person_target` (사용자 정의 혹은 geometry_msgs/PointStamped - 추후 확정)
- `/m1/status` (std_msgs/String)

### 3.2 구독 토픽
- `/localization/pose` (geometry_msgs/PoseStamped, frame_id=map)
- `/scan` (sensor_msgs/LaserScan)

### 3.3 M4 (Route Recorder) 연동 API
- `/route/record/start` (Service / Action)
- `/route/record/stop` (Service / Action)
- `/route/record/pause`, `resume`, `status` 등
