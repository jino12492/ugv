# TASKS: LIMO Pro 개발 작업 현황판

이 문서는 프로젝트의 세부 태스크 진척도를 추적하는 작업 현황판입니다.

---

## 1. 프로젝트 기초 설계 및 설계 문서화

*   [x] **DONE**: 현재 LIMO Pro 환경 조사 (`docs/ENVIRONMENT_REPORT.md` 생성)
*   [x] **DONE**: 요구사항 정의서 (`docs/PRD.md` 생성)
*   [x] **DONE**: 아키텍처 설계 (`docs/SYSTEM_ARCHITECTURE.md` 생성)
*   [x] **DONE**: 개발 계획 및 로드맵 수립 (`docs/ROADMAP.md` 생성)
*   [x] **DONE**: 태스크 목록 작성 (`docs/TASKS.md` 생성)

---

## 2. ROS 2 패키지 및 공통 인프라 구축

*   [ ] **TODO**: 기존 패키지 `limo_ros2_application` 설정 수정 (`setup.py`에 신규 entry_points 매핑 등록)
*   [ ] **TODO**: 공통 파라미터 구성 (`params/common.yaml`, `params/limo_pro.yaml`, `params/husky.yaml`)
*   [ ] **TODO**: 로봇 주행 통제 중계 노드(`rescue_robot_command_interface.py`) 구현
*   [ ] **TODO**: 비상 정지 및 충돌 방지 수신 스크립트 (`rescue_safety_supervisor.py`) 구현

---

## 3. Mode 1 (앞 사람 추종) 구현 태스크

*   [ ] **TODO**: OpenCV/PyTorch 기반 사람 검출 노드 구현 (`rescue_person_detector.py`)
*   [ ] **TODO**: 다인원 중 단일 타겟 추적 노드 개발 (`rescue_target_tracker.py`)
*   [ ] **TODO**: 바운딩 박스 내 Depth 미디언 필터 구현 (`rescue_depth_estimator.py`)
*   [ ] **TODO**: 거리 및 방향 오차 극좌표 수렴 기반 속도 제어 노드 개발 (`rescue_follow_controller.py`)
*   [ ] **TODO**: LiDAR 활용 전방 충돌 방지 세이프티 노드 구현 (`rescue_safety_supervisor.py`)
*   [ ] **TODO**: 오도메트리 기반 Waypoint 경로 기록기 개발 (`rescue_path_recorder.py`)
*   [ ] **TODO**: 시스템 FSM 관리 노드 개발 (`rescue_mission_manager.py`)

---

## 4. 빌드 및 테스트 태스크

*   [ ] **TODO**: Python 패키지 단위 테스트 작성 (`test/` 폴더 내 단위 테스트 코드)
*   [ ] **TODO**: 패키지 전체 colcon 빌드 검증 및 링킹 오차 수정
*   [ ] **TODO**: Dry-run 런치 파일 작성 및 센서 데이터 연동 테스트
*   [ ] **TODO**: 디버깅 이미지(`/person_follow/debug_image`) 오프셋 시각화 검증
*   [ ] **NEEDS_REAL_ROBOT_TEST**: 사용자 승인 하에 모터 구동 실차 주행성 테스트
*   [ ] **NEEDS_REAL_ROBOT_TEST**: 장애물 돌발 출현 시 LiDAR 비상 정지 작동 성능 검증
