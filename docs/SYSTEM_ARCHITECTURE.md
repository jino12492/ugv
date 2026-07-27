# SYSTEM_ARCHITECTURE: LIMO Pro 자율 구조지원 로봇 아키텍처

이 문서는 프로젝트의 전체 노드 구성, 데이터의 흐름, 그리고 안전 제어 구조와 모듈 간의 공통 인터페이스 설계를 정의합니다.

---

## 1. 전체 노드 구성 및 데이터 흐름

전체 제어 시스템은 역할별로 완전히 독립된 모듈형 ROS 2 노드로 설계되어 결합되어 작동합니다.

```
       [Camera Image]          [LiDAR Scan]          [IMU / Odom]
             │                      │                     │
             ▼                      ▼                     ▼
    ┌─────────────────┐    ┌─────────────────┐   ┌─────────────────┐
    │ person_detector │    │safety_supervisor│   │  path_recorder  │
    └────────┬────────┘    └────────┬────────┘   └─────────────────┘
             │                      │
             ▼                      │
    ┌─────────────────┐             │
    │ target_tracker  │             │
    └────────┬────────┘             │
             │                      │
             ▼                      │
    ┌─────────────────┐             │
    │ depth_estimator │             │
    └────────┬────────┘             │
             │                      │
             ▼                      │
    ┌─────────────────┐             │
    │follow_controller│             │
    └────────┬────────┘             │
             │                      │
    [debug_cmd_vel] (Dry-run)       │
             │                      │
             ▼                      ▼
    ┌────────────────────────────────────────┐
    │            mission_manager             │
    │         (State Machine Control)        │
    └────────────────┬───────────────────────┘
                     │
            [filtered_cmd_vel]
                     │
                     ▼
    ┌────────────────────────────────────────┐
    │        robot_command_interface         │
    │       (E-stop & Final Drive Pub)       │
    └────────────────┬───────────────────────┘
                     │
                 [/cmd_vel]
                     │
                     ▼
             [LIMO Pro / Husky]
```

### A. 주요 노드 기능 요약
1.  **`rescue_person_detector`**: RGB 이미지에서 사람 바운딩 박스를 탐지합니다.
2.  **`rescue_target_tracker`**: 다수의 사람 중 특정 추종 대상을 지정하고 ID를 유지합니다.
3.  **`rescue_depth_estimator`**: 탐지된 대상 영역의 Depth 픽셀 중앙값(Median)을 필터링해 신뢰할 수 있는 거리를 도출합니다.
4.  **`rescue_follow_controller`**: 거리 및 헤딩 편차를 기반으로 추종 제어 속도(`debug_cmd_vel`)를 계산합니다.
5.  **`rescue_safety_supervisor`**: LiDAR 전방 구역 장애물 판단 및 센서 타임아웃 감시를 통해 비상 제동 신호를 생성합니다.
6.  **`rescue_mission_manager`**: 로봇의 현재 작동 모드(상태 머신)를 제어하고 모드 변경에 따라 데이터를 조율합니다.
7.  **`rescue_robot_command_interface`**: 최종 하드웨어 전송용 `/cmd_vel`을 발행하며, E-Stop 상황 시 명령 강제 차단 및 `0` 명령을 전송합니다.
8.  **`rescue_path_recorder`**: 주행한 오도메트리 경로를 저장하고, 복귀 시 역순 경로 관리를 수행합니다.

---

## 2. 상태 머신 (State Machine) 설계

`mission_manager` 노드에서 관리하는 상위 유한 상태 머신(FSM) 구조는 다음과 같습니다.

```mermaid
stateDiagram-v2
    [*] --> SYSTEM_INIT
    SYSTEM_INIT --> WAITING_FOR_SENSORS
    WAITING_FOR_SENSORS --> IDLE : All Sensors Ok
    
    state IDLE {
        [*] --> READY
    }
    
    IDLE --> PERSON_SEARCH : Start Follow Command
    PERSON_SEARCH --> PERSON_TRACKING : Target Detected
    PERSON_TRACKING --> PERSON_FOLLOWING : Target Lock-on
    
    PERSON_FOLLOWING --> TARGET_LOST : Distance/Vis Loss > timeout
    TARGET_LOST --> PERSON_SEARCH : Re-detect Target
    TARGET_LOST --> IDLE : Search Timeout
    
    PERSON_FOLLOWING --> CASUALTY_STOP : Emergency / Injury Signal (Mode 2)
    PERSON_TRACKING --> CASUALTY_STOP
    
    state CASUALTY_STOP {
        [*] --> STOPPED
        STOPPED --> TRAILER_SEARCH : Connect Command (Mode 3)
    }
    
    TRAILER_SEARCH --> TRAILER_APPROACH : Docking Marker Detected
    TRAILER_APPROACH --> TRAILER_ALIGN
    TRAILER_ALIGN --> TRAILER_CONNECT
    TRAILER_CONNECT --> CONNECTION_CHECK
    CONNECTION_CHECK --> RETURN_PREPARE : Connection Success
    
    RETURN_PREPARE --> RETURN_FOLLOW_PATH : Start Return Command (Mode 4)
    RETURN_FOLLOW_PATH --> RETURN_ARRIVED : Reached Start Point
    
    %% Global Transition for Safety
    PERSON_FOLLOWING --> EMERGENCY_STOP : LiDAR Obstacle / E-Stop
    RETURN_FOLLOW_PATH --> EMERGENCY_STOP
    EMERGENCY_STOP --> IDLE : Reset
```

---

## 3. LIMO Pro와 Husky 공통 인터페이스 설계

소형 플랫폼인 LIMO Pro에서 복합 기능 검증 후 Husky로 아키텍처 손상 없이 그대로 이식하기 위해 아래의 매핑 기법을 적용합니다.

### A. 파라미터 분리 및 Robot Profile 적용
토픽 경로 및 물리 리미트 정보를 코드에 하드코딩하지 않고, `params/` 하위의 YAML 파라미터 파일로 분리합니다.

*   `common.yaml`: 노드의 주기, 타임아웃 임계치, 필터 계수 등 공통 매개변수
*   `limo_pro.yaml`: LIMO의 최대 선속도(0.15m/s), 센서 프레임명(`base_link`, `laser_link`), 카메라 토픽 정보
*   `husky.yaml`: Husky의 최대 선속도(0.5m/s), 센서 프레임명(`base_link`, `front_laser`), 카메라 토픽 정보

### B. 가상 드라이기(Dry-run) 안전 차단 구조
*   모든 제어 알고리즘은 실제 하드웨어 구동부로 직접 토픽을 전달하지 않고 `debug_cmd_vel` 등의 중계 토픽을 사용합니다.
*   실제 구동 단계 진입 시 `dry_run` 파라미터를 `false`로 활성화하고 사용자가 최종 서명을 승인해야만 `rescue_robot_command_interface`에서 `/cmd_vel`로 최종 출력됩니다.
