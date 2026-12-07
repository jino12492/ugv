#!/usr/bin/env python3
"""고원 코스 월드: 폭 4 m x 길이 16 m 복도, 평지 -> 긴 오르막 -> 높이가 일정한 고원.

    python3 tools/make_course_world.py      # -> worlds/follow_course.world

    x = -1.5 ........ 4.0 ............ 8.1 ................ 14.5
        |  평지        |  오르막 (약 7도) |  고원 (높이 0.5 m)    |
        로봇 출발 (0,0)                    구조대원이 멈추는 곳 (13.2, 0)

구조대원(actor)은 평지에서 잔해를 비켜 걷다가 오르막을 쭉 올라가 고원 위 장애물 사이를 지나 멈춘다.
로봇은 따라 올라가며 지도를 만들고, 멈추면 지도를 저장한 뒤 내리막으로 출발지까지 돌아온다.

라이다(지면 위 0.116 m)와 지형의 관계
  - 평지에서 오르막을 보면 경사면이 라이다 높이에 닿는 곳(오르막 시작 0.94 m 안)이 벽처럼 찍힌다.
    고원 위에서 뒤를 보면 이 칸을 레이저가 지나가 지워진다. 그래서 SLAM 최대 거리를 14 m 로 둔다
    (config/limo_slam_course.lua).
  - 내리막에서 앞으로 숙이면 경사 끝 너머 바닥을 찍는다. Cartographer 는 min_z 로 거르고,
    Nav2 는 0.8 m 안쪽만 장애물로 본다(config/nav2_return_course.yaml).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from make_follow_world import chaikin, resample  # noqa: E402

DST = os.path.join(HERE, '..', 'worlds', 'follow_course.world')

X0, X1, HALF_W = -1.5, 14.5, 2.0     # 복도 안쪽 범위 (x), 반폭 (y)
WALL_T, WALL_H, LOW_H = 0.15, 1.2, 0.35
RAMP_X0, RAMP_RUN, PLATEAU_H = 4.0, 4.1, 0.5
PLATEAU_X0 = RAMP_X0 + RAMP_RUN

# 구조대원 경로 (월드 좌표 m)
ROUTE = [
    (1.5, 0.0), (2.4, -0.45), (3.4, -0.35), (4.3, 0.0),       # 평지: 잔해 상자를 비켜 감
    (6.0, 0.05), (8.3, 0.1),                                   # 오르막을 쭉 올라감
    (9.4, 0.5), (10.4, 0.55), (11.1, 0.0), (11.9, -0.5),      # 고원: 잔해와 드럼통 사이
    (12.7, -0.3), (13.2, 0.0),
]
SPEED, DELAY_START, STEP = 0.4, 40.0, 0.25   # 화면 없는 gzserver 는 카메라 준비에 약 30 s 걸린다

# 장애물: (이름, 'box'|'cyl', x, y, 크기(box: 반폭 x, 반폭 y / cyl: 반지름), 높이, 색)
GREY, RUST, BLUE, WOOD = (0.45, 0.42, 0.38), (0.75, 0.30, 0.10), (0.15, 0.35, 0.65), (0.55, 0.38, 0.20)
OBSTACLES = [
    ('crate_1', 'box', 2.6, 0.65, (0.30, 0.25), 0.50, WOOD),
    ('barrel_1', 'cyl', 0.8, -1.45, (0.22,), 0.60, RUST),
    ('rubble_1', 'box', 10.3, -0.55, (0.35, 0.30), 0.40, GREY),
    ('barrel_2', 'cyl', 11.8, 0.65, (0.22,), 0.60, BLUE),
    # 긴 복도에서 SLAM 이 앞뒤 위치를 잃지 않도록 벽에 붙인 기둥
    ('pillar_a', 'box', -0.3, 1.75, (0.20, 0.20), 1.2, GREY),
    ('pillar_b', 'box', 1.7, 1.75, (0.20, 0.20), 1.2, GREY),
    ('pillar_c', 'box', 9.4, 1.75, (0.20, 0.20), 1.0, GREY),
    ('pillar_d', 'box', 12.9, 1.75, (0.20, 0.20), 1.0, GREY),
]


def ground_height(x, y=0.0):
    if x <= RAMP_X0:
        return 0.0
    if x >= PLATEAU_X0:
        return PLATEAU_H
    return PLATEAU_H * (x - RAMP_X0) / RAMP_RUN


def clearance(p):
    best = (1e9, '')
    for name, kind, cx, cy, size, _, _ in OBSTACLES:
        if kind == 'cyl':
            d = max(math.hypot(p[0] - cx, p[1] - cy) - size[0], 0.0)
        else:
            d = math.hypot(max(abs(p[0] - cx) - size[0], 0.0), max(abs(p[1] - cy) - size[1], 0.0))
        best = min(best, (d, name))
    walls = min(HALF_W - abs(p[1]), p[0] - X0, X1 - p[0])
    return min(best, (walls, 'wall'))


def box_model(name, pose, size, rgb, mu=True):
    r, g, b = rgb
    fr = '<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>' if mu else ''
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <collision name="c"><geometry><box><size>{size}</size></box></geometry>{fr}</collision>
        <visual name="v"><geometry><box><size>{size}</size></box></geometry>
          <material><ambient>{r * 0.7:.2f} {g * 0.7:.2f} {b * 0.7:.2f} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>
    </model>"""


def terrain_xml():
    out = []
    L = X1 - X0 + 2 * WALL_T
    cx = (X0 + X1) / 2
    wall = (0.80, 0.80, 0.82)
    out.append(box_model('wall_left', f'{cx} {HALF_W + WALL_T / 2} {WALL_H / 2} 0 0 0', f'{L} {WALL_T} {WALL_H}', wall, False))
    # 카메라 쪽 벽(y<0)은 지면 위 LOW_H 만큼만 세워 고원 높이가 옆에서 보이게 한다 (평지·오르막·고원 3 조각)
    yr = -HALF_W - WALL_T / 2
    fl = RAMP_X0 - X0 + WALL_T
    out.append(box_model('wall_right_floor', f'{X0 - WALL_T + fl / 2:.3f} {yr} {LOW_H / 2} 0 0 0', f'{fl:.3f} {WALL_T} {LOW_H}', wall, False))
    th = math.atan2(PLATEAU_H, RAMP_RUN)
    Lr = math.hypot(RAMP_RUN, PLATEAU_H)
    mx, mz = RAMP_X0 + RAMP_RUN / 2, PLATEAU_H / 2 + LOW_H / 2
    out.append(box_model('wall_right_ramp', f'{mx:.3f} {yr} {mz:.3f} 0 {-th:.5f} 0', f'{Lr + 0.05:.3f} {WALL_T} {LOW_H}', wall, False))
    pl = X1 + WALL_T - PLATEAU_X0
    out.append(box_model('wall_right_plateau', f'{PLATEAU_X0 + pl / 2:.3f} {yr} {PLATEAU_H / 2 + LOW_H / 2} 0 0 0',
                         f'{pl:.3f} {WALL_T} {PLATEAU_H + LOW_H}', wall, False))
    out.append(box_model('wall_start', f'{X0 - WALL_T / 2} 0 {WALL_H / 2} 0 0 0', f'{WALL_T} {2 * HALF_W} {WALL_H}', wall, False))
    out.append(box_model('wall_end', f'{X1 + WALL_T / 2} 0 {(WALL_H + PLATEAU_H) / 2} 0 0 0',
                         f'{WALL_T} {2 * HALF_W} {WALL_H + PLATEAU_H}', wall, False))
    # 고원: 높이 PLATEAU_H 의 큰 상자
    earth = (0.62, 0.50, 0.32)
    plen = X1 - PLATEAU_X0
    out.append(box_model('plateau', f'{PLATEAU_X0 + plen / 2:.3f} 0 {PLATEAU_H / 2} 0 0 0',
                         f'{plen:.3f} {2 * HALF_W} {PLATEAU_H}', earth))
    # 오르막: 기울인 상자. 윗면이 (RAMP_X0, 0) 에서 (PLATEAU_X0, PLATEAU_H) 까지 이어진다
    T = 0.3
    th = math.atan2(PLATEAU_H, RAMP_RUN)
    Lr = math.hypot(RAMP_RUN, PLATEAU_H)
    mx, mz = RAMP_X0 + RAMP_RUN / 2, PLATEAU_H / 2
    cxr, czr = mx + math.sin(th) * T / 2, mz - math.cos(th) * T / 2
    out.append(box_model('ramp', f'{cxr:.4f} 0 {czr:.4f} 0 {-th:.5f} 0', f'{Lr:.4f} {2 * HALF_W} {T}', (0.70, 0.58, 0.38)))
    for name, kind, ox, oy, size, hgt, rgb in OBSTACLES:
        z0 = ground_height(ox)
        if kind == 'cyl':
            r, g, b = rgb
            geo = f'<cylinder><radius>{size[0]}</radius><length>{hgt}</length></cylinder>'
            out.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{ox} {oy} {z0 + hgt / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry>{geo}</geometry></collision>
        <visual name="v"><geometry>{geo}</geometry>
          <material><ambient>{r * 0.7:.2f} {g * 0.7:.2f} {b * 0.7:.2f} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>
    </model>""")
        else:
            out.append(box_model(name, f'{ox} {oy} {z0 + hgt / 2:.3f} 0 0 0', f'{2 * size[0]} {2 * size[1]} {hgt}', rgb, False))
    return '\n'.join(out)


def main():
    path = resample(chaikin(ROUTE), STEP)
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))
    worst = min(clearance(p) for p in path)
    wps, t = [], 0.0
    for i, p in enumerate(path):
        if i > 0:
            t += math.hypot(p[0] - path[i - 1][0], p[1] - path[i - 1][1]) / SPEED
        q = path[i + 1] if i < len(path) - 1 else p
        o = p if i < len(path) - 1 else path[i - 1]
        yaw = math.atan2(q[1] - o[1], q[0] - o[0])
        wps.append((t, p[0], p[1], ground_height(p[0]), yaw))
    wps.append((t + 1.0,) + wps[-1][1:])
    wp_xml = '\n'.join(f'          <waypoint><time>{tt:.2f}</time><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose></waypoint>'
                       for tt, x, y, z, yaw in wps)

    world = f"""<?xml version="1.0" ?>
<!-- tools/make_course_world.py 가 만든 파일. 직접 고치지 말고 스크립트를 고친다. -->
<sdf version="1.6">
  <world name="follow_course">
    <light name="sun" type="directional">
      <cast_shadows>1</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.5 -0.8</direction>
    </light>
    <include><uri>model://ground_plane</uri></include>
    <physics type="ode">
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>333</real_time_update_rate>
    </physics>
    <scene><shadows>true</shadows><ambient>0.5 0.5 0.5 1</ambient></scene>

{terrain_xml()}

    <!-- 걷는 사람(구조대원 역). 충돌 형상이 없어 라이다에는 안 보인다. -->
    <actor name="rescuer">
      <pose>{ROUTE[0][0]} {ROUTE[0][1]} 0 0 0 {wps[0][4]:.4f}</pose>
      <skin><filename>walk.dae</filename><scale>1.0</scale></skin>
      <animation name="walking"><filename>walk.dae</filename><scale>1.0</scale><interpolate_x>true</interpolate_x></animation>
      <script>
        <loop>false</loop>
        <delay_start>{DELAY_START}</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walking" tension="0.5">
{wp_xml}
        </trajectory>
      </script>
    </actor>

    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>20.0</update_rate>
    </plugin>

    <!-- 발표용: 복도 옆 위에서 전체를 비스듬히 보는 카메라 (오르막·고원 높이가 보이게) -->
    <model name="overview_cam">
      <static>true</static>
      <pose>6.5 -10.0 5.8 0 0.50 1.5708</pose>
      <link name="link">
        <sensor name="overview" type="camera">
          <always_on>1</always_on>
          <update_rate>10</update_rate>
          <camera>
            <horizontal_fov>1.30</horizontal_fov>
            <image><width>960</width><height>720</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>80</far></clip>
          </camera>
          <plugin name="overview_cam_plugin" filename="libgazebo_ros_camera.so">
            <ros><namespace>/overview</namespace></ros>
            <camera_name>cam</camera_name>
            <frame_name>overview_cam_link</frame_name>
          </plugin>
        </sensor>
      </link>
    </model>
  </world>
</sdf>
"""
    os.makedirs(os.path.dirname(DST), exist_ok=True)
    open(DST, 'w', encoding='utf-8').write(world)
    print(f'저장: {os.path.normpath(DST)}')
    print(f'복도 {X1 - X0:.1f} x {2 * HALF_W:.1f} m, 오르막 {math.degrees(math.atan2(PLATEAU_H, RAMP_RUN)):.1f}도, 고원 높이 {PLATEAU_H} m')
    print(f'경로 길이 {length:.1f} m, 걷는 시간 {length / SPEED:.0f} s (+ 시작 대기 {DELAY_START:.0f} s)')
    print(f'장애물·벽과 가장 가까운 거리 {worst[0]:.2f} m ({worst[1]})')


if __name__ == '__main__':
    main()
