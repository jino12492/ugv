#!/usr/bin/env python3
"""추종 시연용 Gazebo 월드를 만든다.

limo_car/worlds/slam_test.world(6 m x 8 m 방)를 그대로 가져와 다음 세 가지를 더한다.
  1. 걷는 사람(Gazebo actor, 이름 rescuer): 아래 ROUTE 를 따라 걷고 끝에서 멈춘다.
  2. gazebo_ros_state 플러그인: 사람과 로봇의 실제 위치(/gazebo/model_states). 평가 전용.
  3. 위에서 내려다보는 카메라(/overview/cam/image_raw): 발표용 영상 기록.

경로를 바꾸려면 ROUTE 만 고치고 다시 실행한다.
    python3 tools/make_follow_world.py            # 평지  -> worlds/follow_demo.world
    python3 tools/make_follow_world.py --terrain  # 언덕·장애물 추가 -> worlds/follow_demo_terrain.world

--terrain 에서 더하는 것 (HILLS, EXTRA_OBSTACLES)
  - 낮은 언덕 2개: 오르막·평탄·내리막 상자 3개로 만든다. 높이는 라이다(지면 위 0.116 m)보다 낮아
    평지에서는 라이다에 보이지 않는다. 로봇이 경사에서 앞으로 숙일 때 바닥을 찍는 점은
    Cartographer 의 min_z 로 거른다(config/limo_slam_sim.lua).
  - 잔해 상자·드럼통 장애물. 사람 경로와 충분히 떨어지게 두고, 실행 때 최소 거리를 출력한다.
  - 사람(actor)의 높이를 언덕 높이에 맞춘다.
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, '..', '..', 'limo_ros2', 'limo_car', 'worlds', 'slam_test.world')
TERRAIN = '--terrain' in sys.argv
DST = os.path.join(HERE, '..', 'worlds', 'follow_demo_terrain.world' if TERRAIN else 'follow_demo.world')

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

# --- --terrain 전용 ---
# 언덕: (이름, 중심 x, y, 진행 방향 'x'|'y', 가로 폭, 오르막 수평 길이, 꼭대기 길이, 높이)
HILLS = [
    ('hill_west', -2.37, -1.0, 'y', 1.10, 0.80, 0.60, 0.09),   # 서쪽 통로를 가로막는 언덕 (경사 약 6.4도)
    ('hill_east', 2.25, -1.0, 'y', 1.00, 0.55, 0.30, 0.06),    # 동쪽 통로의 낮은 둔덕 (약 6.2도)
]
# 장애물: (이름, 종류 'box'|'cyl', 중심 x, y, 크기(box: 반폭 x, 반폭 y / cyl: 반지름), 높이, 색 RGB)
EXTRA_OBSTACLES = [
    ('rubble_1', 'box', 1.00, -0.65, (0.20, 0.15), 0.35, (0.45, 0.42, 0.38)),
    ('barrel_1', 'cyl', -0.55, -1.45, (0.20,), 0.60, (0.75, 0.30, 0.10)),
    ('barrel_2', 'cyl', -1.65, 0.90, (0.18,), 0.60, (0.15, 0.35, 0.65)),
    ('rubble_2', 'box', 2.35, 2.40, (0.30, 0.25), 0.40, (0.45, 0.42, 0.38)),
    ('rubble_3', 'box', 0.20, -3.30, (0.35, 0.20), 0.30, (0.45, 0.42, 0.38)),
]
if TERRAIN:
    # 화면 없는 gzserver 는 위쪽 카메라 렌더링 준비에 시뮬레이션 시간 약 30 s 가 걸린다.
    # 그 전에 걷기 시작하면 발표 영상 앞부분이 빠지므로 더 기다렸다 출발한다.
    DELAY_START = 40.0
    for n, kind, cx, cy, size, _, _ in EXTRA_OBSTACLES:
        hx, hy = (size[0], size[0]) if kind == 'cyl' else size
        BOXES.append((n, cx, cy, hx, hy))


def hill_height(x, y):
    """(x, y) 지면 높이. 언덕 밖이면 0."""
    if not TERRAIN:
        return 0.0
    for _, cx, cy, axis, width, run, top, h in HILLS:
        u, v = (y - cy, x - cx) if axis == 'y' else (x - cx, y - cy)
        if abs(v) > width / 2:
            continue
        a = abs(u)
        if a <= top / 2:
            return h
        if a <= top / 2 + run:
            return h * (1 - (a - top / 2) / run)
    return 0.0


def terrain_xml():
    if not TERRAIN:
        return ''
    out = ['    <!-- ===== --terrain: 언덕과 장애물 ===== -->']
    T = 0.2   # 상자 두께
    for name, cx, cy, axis, width, run, top, h in HILLS:
        th = math.atan2(h, run)
        L = math.hypot(run, h)
        parts = [('top', 0.0, top, h - T / 2, 0.0)]
        for sgn, side in ((-1, 'up'), (1, 'down')):
            d = sgn * (top / 2 + run / 2)
            # 경사 상자의 윗면 가운데가 높이 h/2 에 오도록 중심을 법선 방향으로 T/2 내린다
            zc = h / 2 - (T / 2) * math.cos(th)
            off = (T / 2) * math.sin(th) * (-sgn)
            parts.append((side, d + off, L, zc, sgn * th))
        links = []
        for side, d, length, zc, ang in parts:
            if axis == 'y':
                pose = f'{cx:.3f} {cy + d:.3f} {zc:.4f} {-ang:.4f} 0 0'
                size = f'{width:.3f} {length:.4f} {T}'
            else:
                pose = f'{cx + d:.3f} {cy:.3f} {zc:.4f} 0 {ang:.4f} 0'
                size = f'{length:.4f} {width:.3f} {T}'
            links.append(f"""      <link name="{side}">
        <pose>{pose}</pose>
        <collision name="c"><geometry><box><size>{size}</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>{size}</size></box></geometry>
          <material><ambient>0.42 0.33 0.20 1</ambient><diffuse>0.62 0.50 0.32 1</diffuse></material></visual>
      </link>""")
        out.append(f'    <model name="{name}">\n      <static>true</static>\n' + '\n'.join(links) + '\n    </model>')
    for name, kind, cx, cy, size, hgt, rgb in EXTRA_OBSTACLES:
        geo = (f'<cylinder><radius>{size[0]}</radius><length>{hgt}</length></cylinder>' if kind == 'cyl'
               else f'<box><size>{2 * size[0]} {2 * size[1]} {hgt}</size></box>')
        r, g, b = rgb
        out.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx} {cy} {hgt / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry>{geo}</geometry></collision>
        <visual name="v"><geometry>{geo}</geometry>
          <material><ambient>{r * 0.7:.2f} {g * 0.7:.2f} {b * 0.7:.2f} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>
    </model>""")
    return '\n'.join(out) + '\n'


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
        f'          <waypoint><time>{tt:.2f}</time><pose>{x:.3f} {y:.3f} {hill_height(x, y):.3f} 0 0 {yaw:.4f}</pose></waypoint>'
        for tt, x, y, yaw in wps)

    extra = '\n' + terrain_xml() + f"""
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
    if TERRAIN:
        # 언덕 그림자가 보이도록 해를 비스듬히
        world = world.replace('<world name="follow_demo">', '<world name="follow_demo_terrain">')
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
