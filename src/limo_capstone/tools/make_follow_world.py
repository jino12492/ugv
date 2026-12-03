#!/usr/bin/env python3
"""추종 시연용 Gazebo 월드를 만든다.

limo_car/worlds/slam_test.world(6 m x 8 m 방)를 그대로 가져와 다음 세 가지를 더한다.
  1. 걷는 사람(Gazebo actor, 이름 rescuer): 아래 ROUTE 를 따라 걷고 끝에서 멈춘다.
  2. gazebo_ros_state 플러그인: 사람과 로봇의 실제 위치(/gazebo/model_states). 평가 전용.
  3. 위에서 내려다보는 카메라(/overview/cam/image_raw): 발표용 영상 기록.

경로를 바꾸려면 ROUTE 만 고치고 다시 실행한다.
    python3 tools/make_follow_world.py
"""
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'limo_ros2', 'limo_car', 'worlds', 'slam_test.world')
DST = os.path.join(HERE, '..', 'worlds', 'follow_demo.world')

# 사람이 걷는 경로(월드 좌표, m). 로봇은 (0, 0)에서 +x 를 보고 출발한다.
# 동쪽 -> 책상 위쪽 -> 남쪽 -> 서쪽 벽 -> 칸막이 서쪽 틈 -> 칸막이 안쪽 방에서 멈춤.
ROUTE = [
    (1.5, 0.0),
    (2.2, -0.6),
    (2.2, -1.4),
    (0.3, -1.7),
    (-0.8, -2.6),
    (-1.8, -2.8),
    (-2.4, -2.0),
    (-2.4, -0.5),
    (-2.35, 1.5),
    (-2.2, 2.8),
    (-1.5, 3.35),
    (-0.3, 3.35),
]
SPEED = 0.4          # 걷는 속도 m/s
DELAY_START = 15.0   # 시뮬레이션 시작 후 걷기 시작까지(s). SLAM 과 로봇이 뜰 시간.
STEP = 0.25          # 경유점 간격 m

# 충돌 여유 확인용 장애물 (중심 x, y, 반폭 x, 반폭 y). slam_test.world 와 같은 값.
BOXES = [
    ('pillar_1', 1.0, 1.5, 0.25, 0.25),
    ('pillar_2', -1.5, -1.0, 0.25, 0.25),
    ('partition_h', -0.5, 2.0, 1.0, 0.05),
    ('partition_v', 0.5, 2.75, 0.05, 0.75),
    ('desk', 1.5, -2.5, 0.66, 0.47),      # 0.3 rad 돌아간 책상을 감싸는 상자
    ('cylinder', -1.0, 2.5, 0.25, 0.25),
    ('wall_n', 0.0, 4.0, 3.0, 0.075),
    ('wall_s', 0.0, -4.0, 3.0, 0.075),
    ('wall_e', 3.0, 0.0, 0.075, 4.0),
    ('wall_w', -3.0, 0.0, 0.075, 4.0),
]


def chaikin(pts, iters=3):
    """모서리를 둥글게 깎는다(양 끝점은 유지)."""
    for _ in range(iters):
        out = [pts[0]]
        for a, b in zip(pts[:-1], pts[1:]):
            out.append((0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1]))
            out.append((0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1]))
        out.append(pts[-1])
        pts = out
    return pts


def resample(pts, step):
    out = [pts[0]]
    carry = 0.0
    for a, b in zip(pts[:-1], pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        d = step - carry
        while d <= seg:
            t = d / seg
            out.append((a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))
            d += step
        carry = (carry + seg) % step
    if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 0.05:
        out.append(pts[-1])
    return out


def clearance(p):
    best = (1e9, '')
    for name, cx, cy, hx, hy in BOXES:
        dx = max(abs(p[0] - cx) - hx, 0.0)
        dy = max(abs(p[1] - cy) - hy, 0.0)
        d = math.hypot(dx, dy)
        if d < best[0]:
            best = (d, name)
    return best


def main():
    path = resample(chaikin(ROUTE), STEP)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))
    worst = min(clearance(p) for p in path)

    wps = []
    t = 0.0
    for i, p in enumerate(path):
        if i > 0:
            t += math.hypot(p[0] - path[i - 1][0], p[1] - path[i - 1][1]) / SPEED
        a = path[min(i + 1, len(path) - 1)]
        b = path[max(i - 1, 0)] if i == len(path) - 1 else p
        if i == len(path) - 1:
            yaw = math.atan2(p[1] - b[1], p[0] - b[0])
        else:
            yaw = math.atan2(a[1] - p[1], a[0] - p[0])
        wps.append((t, p[0], p[1], yaw))
    wps.append((t + 1.0, wps[-1][1], wps[-1][2], wps[-1][3]))  # 끝에서 멈춰 서 있기

    wp_xml = '\n'.join(
        f'          <waypoint><time>{tt:.2f}</time><pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.4f}</pose></waypoint>'
        for tt, x, y, yaw in wps)

    extra = f"""
    <!-- ===== 아래는 tools/make_follow_world.py 가 넣은 부분 ===== -->

    <!-- 걷는 사람(구조대원 역). 충돌 형상이 없어 라이다에는 안 보이고 카메라에만 보인다. -->
    <actor name="rescuer">
      <pose>{ROUTE[0][0]} {ROUTE[0][1]} 0 0 0 {wps[0][3]:.4f}</pose>
      <skin>
        <filename>walk.dae</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walking">
        <filename>walk.dae</filename>
        <scale>1.0</scale>
        <interpolate_x>true</interpolate_x>
      </animation>
      <script>
        <loop>false</loop>
        <delay_start>{DELAY_START}</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walking" tension="0.5">
{wp_xml}
        </trajectory>
      </script>
    </actor>

    <!-- 사람·로봇의 실제 위치를 ROS 로 내보낸다. 추종 성능 평가에만 쓴다. -->
    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros>
        <namespace>/gazebo</namespace>
      </ros>
      <update_rate>20.0</update_rate>
    </plugin>

    <!-- 발표용: 방 전체를 비스듬히 내려다보는 고정 카메라 -->
    <model name="overview_cam">
      <static>true</static>
      <pose>0 -9.0 9.0 0 0.78 1.5708</pose>
      <link name="link">
        <sensor name="overview" type="camera">
          <always_on>1</always_on>
          <update_rate>10</update_rate>
          <camera>
            <horizontal_fov>0.80</horizontal_fov>
            <image><width>960</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>60</far></clip>
          </camera>
          <plugin name="overview_cam_plugin" filename="libgazebo_ros_camera.so">
            <ros><namespace>/overview</namespace></ros>
            <camera_name>cam</camera_name>
            <frame_name>overview_cam_link</frame_name>
          </plugin>
        </sensor>
      </link>
    </model>

  </world>"""

    world = open(SRC, encoding='utf-8').read()
    world = world.replace('<world name="slam_test">', '<world name="follow_demo">')
    head, sep, tail = world.rpartition('</world>')
    assert sep, 'slam_test.world 에서 </world> 를 찾지 못함'
    os.makedirs(os.path.dirname(DST), exist_ok=True)
    with open(DST, 'w', encoding='utf-8') as f:
        f.write(head.rstrip() + '\n' + extra + tail)

    print(f'저장: {os.path.normpath(DST)}')
    print(f'경로 길이 {length:.1f} m, 걷는 시간 {length / SPEED:.0f} s (+ 시작 대기 {DELAY_START:.0f} s)')
    print(f'장애물과 가장 가까운 거리 {worst[0]:.2f} m ({worst[1]})')
    print(f'끝 지점 ({path[-1][0]:.2f}, {path[-1][1]:.2f})')


if __name__ == '__main__':
    main()
