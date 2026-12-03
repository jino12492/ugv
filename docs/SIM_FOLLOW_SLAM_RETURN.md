# 시뮬레이션: 사람 추종 → 지도 작성·저장 → 자율 복귀

Gazebo Classic 11 + ROS 2 Humble 에서 다음 흐름을 한 번에 돌린다.

1. 구조대원(걷는 사람 모델)이 방 안을 걸어간다.
2. LIMO 가 RGB-D 카메라로 사람을 찾아 1.5 m 거리를 두고 따라간다.
3. 따라가는 동안 Cartographer 가 라이다·IMU·바퀴 주행거리로 지도를 만든다.
4. 사람이 멈추면(또는 복귀 명령을 받으면) 지도를 파일로 저장한다.
5. 저장한 지도를 다시 읽어 Nav2 로 출발지까지 돌아온다.

로봇팔 전달·수거는 아직 포함하지 않았다.

## 실행

```bash
source ~/rescue_ugv_ws/demo/env.sh        # conda 환경일 때. apt 로 설치한 Humble 이면 /opt/ros/humble/setup.bash
cd ~/rescue_ugv_ws && colcon build --packages-select limo_description limo_car limo_capstone limo_sim_fix
source install/setup.bash
ros2 launch limo_capstone follow_demo.launch.py
```

| 인자 | 기본값 | 뜻 |
|---|---|---|
| `perception` | `gt` | `gt`: Gazebo 가 아는 실제 위치(검증 완료). `rgbd`: 카메라로 사람 검출(YOLO11n) — 아직 조정 중 |
| `follower` | `trail` | `trail`: 사람이 지나간 길을 따라감. `direct`: 사람 쪽으로 곧장 감(기존 `limo_follower`) |
| `auto_return` | `true` | 사람이 6초 서 있으면 자동 복귀. `false` 면 아래 명령을 기다림 |
| `gui`, `rviz` | `true` | Gazebo / RViz 화면 |
| `output_dir` | `~/limo_mission` | 지도·영상·기록 저장 위치 |
| `camera_pitch` | `0.2` | 카메라를 위로 든 각도(rad) |

수동 복귀 명령(실물에서는 구조대원의 버튼 자리):

```bash
ros2 topic pub --once /mission/command std_msgs/msg/String "data: return"
```

## 결과물 (`output_dir`)

| 파일 | 내용 |
|---|---|
| `map.pgm`, `map.yaml` | 저장한 지도 (Nav2 형식, 복귀에 사용) |
| `map.pbstream` | Cartographer 내부 상태 |
| `demo.mp4` | 위에서 본 장면 + SLAM 지도 + 로봇 카메라를 합친 발표용 영상 |
| `timeline.csv` | 0.1 초 간격의 상태, 로봇·사람 실제 위치, 인식 결과 |
| `summary.json` | 추종 거리 오차, 추적 유지율, 복귀 오차 (Gazebo 실제 위치 기준) |
| `mission_result.json` | 상태 전환 시각, 출발지, 복귀 성공 여부 |

## 구성

```
카메라(RGB-D) ─ person_perception_rgbd ─ /m1/person_target ─ limo_trail_follower ─ /m1/cmd_vel ─┐
라이다 ─ limo_obstacle_avoidance ─ /e_stop ───────────────────────────────┘                    │
라이다·IMU·주행거리 ─ Cartographer ─ /map, map→odom                                             │
                                                     mission_manager ─ /cmd_vel ◀──────────────┘
                                                       │  WAIT_TARGET → FOLLOW → SAVE_MAP → RETURN → DONE
                                                       └ 지도 저장(map_saver) → return_nav.launch.py(Nav2) → 출발지 목표
```

새로 넣은 파일은 모두 `src/limo_capstone` 안에 있다.

- `launch/follow_demo.launch.py`, `launch/return_nav.launch.py`
- `limo_capstone/person_perception_rgbd.py`, `person_perception_gt.py`, `limo_trail_follower.py`,
  `mission_manager.py`, `demo_recorder.py`, `sim_compat.py`
- `config/follow_demo.yaml`, `config/nav2_return.yaml`
- `worlds/follow_demo.world` (`tools/make_follow_world.py` 로 생성, 사람 경로는 이 스크립트에서 바꾼다)
- `urdf/limo_follow_sim.xacro` (원래 모델 + RGB-D 카메라)

## 기존 파일에서 고친 것

| 파일 | 고친 내용 | 이유 |
|---|---|---|
| `limo_description/urdf/limo_four_diff.xacro` | 구동 플러그인의 바퀴 폭·지름을 앞뒤 쌍마다 적음, 폭을 유효값 0.42 m 로 | 한 쌍만 적으면 뒷바퀴에 기본값(폭 0.34, 지름 0.15)이 들어가 전진 중 거의 돌지 못함. 실제 폭 0.172 를 넣으면 4륜 미끄럼 조향이라 명령 회전의 약 0.4배만 돎(시뮬레이션 측정) |
| `limo_capstone/launch/slam_sim.launch.py` | Cartographer 에 `imu → /imu/data` 연결 추가 | IMU 플러그인은 `/imu/data` 로 내는데 Cartographer 는 `/imu` 를 기다려 지도가 전혀 안 만들어짐 |

## conda(RoboStack) 환경에서만 필요한 우회

apt 로 설치한 ROS 2 Humble(실물 LIMO 포함)에서는 필요 없다. 자동으로 감지된다(`sim_compat.py`).

- `limo_sim_fix` 패키지: conda 빌드의 `cartographer_node` 가 옵션 중복 정의로 시작하자마자 죽어서, 진입부만 고쳐 다시 빌드한 것.
- Cartographer 기본 설정 파일 경로가 깨져 있어 실행 때 우리 설정과 한 폴더로 모은다.

## 알려진 한계

- 사람 모델(Gazebo actor)은 충돌 형상이 없어 라이다에 보이지 않고, 로봇과 부딪히지도 않는다.
- 카메라 시야가 좌우 약 34도라 사람이 모퉁이를 돌면 놓친다. 놓치면 마지막 본 자리까지 가서 돌며 다시 찾는다.
- 지도는 라이다로만 만든다. 카메라는 사람 인식에만 쓴다.
- 시뮬레이션 마찰·조향 특성은 실물과 다르다. 실물에서는 `wheel_separation` 등을 다시 맞춰야 한다.

## 지형 맵 (`world:=`)

| 값 | 내용 |
|---|---|
| `follow_demo` (기본) | 6 x 8 m 평지 방 |
| `follow_demo_terrain` | 같은 방에 낮은 언덕 2개(6~9 cm)와 잔해·드럼통 장애물 |
| `follow_course` | 4 x 16 m 복도: 평지 → 7° 오르막 4.1 m → 높이 0.5 m 고원. 사람이 고원 위에서 멈추면 내리막으로 복귀 |

```bash
ros2 launch limo_capstone follow_demo.launch.py world:=follow_course
```

월드 파일은 `tools/make_follow_world.py [--terrain]`, `tools/make_course_world.py` 로 만든다.
`follow_course` 결과(연구실, 2회): 복귀 성공 2/2, 고원에서 11.7 m 내려와 출발지 오차 0.15·0.17 m, 사람 추적 유지율 99 %.

2D 라이다(지면 위 0.116 m)와 경사의 관계, 그리고 대응:
- 평지에서 오르막을 보면 경사면이 벽처럼 찍힌다. 고원 위에서 뒤를 볼 때 지워지도록 SLAM 최대 거리를 14 m 로 둔다(`config/limo_slam_course.lua`). 저장 지도에 옅은 흔적이 남지만 복귀를 막지는 않았다.
- 경사에서 숙이면 바닥을 찍는다. Cartographer 는 `min_z = -0.03` 으로 거르고, 복귀용 Nav2 는 0.8 m 안쪽만 장애물로 본다(`config/nav2_return_course.yaml`).
- 화면 없는 gzserver 는 위쪽 카메라 준비에 시뮬레이션 시간 약 30~41 s 가 걸려, 사람 출발을 40 s 로 늦췄다.
- `mission_manager` 의 Nav2 준비 확인은 `ros2 lifecycle get --no-daemon` 을 쓴다. ros2 daemon 이 망가지면 복귀를 시작하지 못하던 문제가 있었다.
