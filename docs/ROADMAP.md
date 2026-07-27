# ROADMAP: LIMO Pro 자율 구조지원 로봇 개발 로드맵

이 로드맵은 충북대학교 지능로봇공학과 캡스톤디자인 과제 진행을 위한 단계별 구현 계획을 정의합니다.

---

## 단계별 계획 및 일정

### Phase 1. 개발 환경 구축 및 설계 (완료 목표: 현재 스프린트)
*   [x] LIMO Pro ROS 2 소스코드 분석 및 환경 점검
*   [x] 요구사항 및 프로젝트 명세 수립 (`PRD.md`)
*   [x] 전체 노드 설계 및 아키텍처 수립 (`SYSTEM_ARCHITECTURE.md`)
*   [x] 개발 로드맵 및 작업 명세 수립 (`ROADMAP.md`, `TASKS.md`)
*   [ ] 기존 패키지 `limo_ros2_application` 확장 및 설정 파일 수정

### Phase 2. Mode 1 (앞 사람 추종) 핵심 알고리즘 구현
*   [ ] 비전 기반 경량 사람 검출기(`rescue_person_detector`) 구현
*   [ ] 다인원 매칭 및 단일 타겟 추적기(`rescue_target_tracker`) 개발
*   [ ] Depth ROI 필터링 기반 거리 추정 노드(`rescue_depth_estimator`) 개발
*   [ ] 2D 극좌표 오류 수렴 제어기(`rescue_follow_controller`) 구현
*   [ ] LiDAR 기반 충돌 방지 및 안전 제어기(`rescue_safety_supervisor`) 구현
*   [ ] 로봇 주행 경로 기록을 위한 오도메트리 누적 로거(`rescue_path_recorder`) 개발

### Phase 3. 시뮬레이션 및 Dry-run 검증
*   [ ] 노드별 개별 Python Unit Test 스크립트 작성 및 패키지 빌드 확인
*   [ ] 실제 센서 데이터를 인가하되 구동 모터 명령은 차단하는 **Dry-run 테스트** 실행
*   [ ] Rviz 시각화를 통한 디버그 정보 이미지 확인 및 튜닝
*   [ ] 모터 강제 안전 오프 기능 확인

### Phase 4. 실차 검증 및 Mode 2 (부상자 감지 정지) 개발
*   [ ] 사용자 승인 획득 후 로봇 바퀴 구동(실차 테스트)
*   [ ] 사람 추종 주행 성능 평가 (목표 거리 정밀도 및 반응성 측정)
*   [ ] 부상자 감지 및 정지 커맨드 연동을 통한 주행 궤적 저장 검증 (Mode 2)

### Phase 5. Mode 3 & Mode 4 및 Husky 이식 검증 (향후 단계)
*   [ ] AprilTag 마커를 활용한 트레일러 자동 접근 및 결합 알고리즘 구현 (Mode 3)
*   [ ] 기록된 궤적 데이터 기반 복귀 제어 알고리즘 검증 (Mode 4)
*   [ ] 로봇 파라미터 설정을 통한 Clearpath Husky 플랫폼 이식성 테스트
*   [ ] 최종 주행 성능 평가 및 발표자료 작성
