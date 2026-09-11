#!/usr/bin/env python3
# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Preflight for running the terrain pipeline on a REAL RGB-D camera.

Read-only. It starts no driver, opens no device, publishes nothing, and sends
no motion command. It only inspects what is already running and reports a
go / no-go with the exact reason.

Two modes:

  # geometry only - no ROS graph needed, run this BEFORE you mount the camera
  ros2 run capstone_bringup limo_camera_check.py --geometry

  # live check against a running camera driver
  ros2 run capstone_bringup limo_camera_check.py
  ros2 run capstone_bringup limo_camera_check.py \
      --depth-topic /camera/depth/image_raw \
      --info-topic /camera/depth/camera_info \
      --optical-frame camera_depth_optical_frame --base-frame base_link
"""

import argparse
import math
import sys
import time

OK, WARN, FAIL = 'OK  ', 'WARN', 'FAIL'
_results = []


def record(level, title, detail):
    _results.append((level, title, detail))
    print(f'[{level}] {title}\n       {detail}', flush=True)


# --------------------------------------------------------------- geometry
def geometry_report(height_m, down_deg, hfov_deg, vfov_deg, min_range, max_range,
                    base_link_height_m=None):
    """Where on the floor can this mount actually measure?

    Uses the same convention as capstone_terrain: `down_deg` is how far below
    the horizon the centre ray points. Distances are along the floor, measured
    from the point directly below the lens.
    """
    print('\n=== 장착 기하 / 관측 가능 구간 ===')
    print(f'  렌즈 높이 {height_m:.3f} m, 아래 {down_deg:.1f}°, '
          f'수직 FOV {vfov_deg:.1f}°, 수평 FOV {hfov_deg:.1f}°')
    print(f'  Depth 유효 범위 {min_range:.2f} ~ {max_range:.2f} m (렌즈로부터의 거리)')

    top_deg = down_deg - vfov_deg / 2.0     # 화면 위쪽 광선
    bot_deg = down_deg + vfov_deg / 2.0     # 화면 아래쪽 광선

    def floor_hit(angle_deg):
        """(바닥 수평거리, 렌즈로부터의 직선거리). 바닥에 안 닿으면 None."""
        a = math.radians(angle_deg)
        if a <= 1e-6:
            return None
        return (height_m / math.tan(a), height_m / math.sin(a))

    near = floor_hit(bot_deg)
    far = floor_hit(top_deg)
    centre = floor_hit(down_deg)

    if centre:
        print(f'  중심 시선 바닥 교차 : {centre[0]:.3f} m 앞 (직선거리 {centre[1]:.3f} m)')
    if near:
        print(f'  화면 최하단 광선    : {near[0]:.3f} m 앞 (직선거리 {near[1]:.3f} m)')
    if far:
        print(f'  화면 최상단 광선    : {far[0]:.3f} m 앞 (직선거리 {far[1]:.3f} m)')
    else:
        record(WARN, '화면 위쪽이 지평선 위를 본다',
               f'아래 {down_deg:.1f}° - vFOV/2 = {top_deg:.1f}° 이므로 화면 위쪽 광선은 '
               '바닥에 닿지 않는다. 그 영역은 바닥 지도에 기여하지 않는다.')

    # 유효 거리로 잘린 실제 관측 구간
    def angle_for_slant(r):
        if r < height_m:
            return None
        return math.degrees(math.asin(min(1.0, height_m / r)))

    a_min = angle_for_slant(min_range)   # min_range 에 대응하는 내림각
    a_max = angle_for_slant(max_range)
    lo_deg = min(bot_deg, a_min) if a_min else bot_deg
    hi_deg = max(top_deg, a_max) if a_max else top_deg
    lo_deg = min(lo_deg, bot_deg)
    hi_deg = max(hi_deg, top_deg)

    usable_near_deg = min(bot_deg, a_min) if a_min else bot_deg
    usable_far_deg = max(top_deg, a_max) if a_max else top_deg
    if usable_far_deg <= 0:
        record(FAIL, '유효 관측 구간 없음',
               '유효 depth 범위와 FOV가 겹치는 바닥 영역이 없다.')
        return

    n = floor_hit(usable_near_deg)
    f = floor_hit(usable_far_deg)
    if n and f:
        print(f'\n  ▶ 실제로 측정 가능한 바닥 구간 : '
              f'약 {f[0]:.3f} m ~ {n[0]:.3f} m 앞' if f[0] < n[0] else
              f'\n  ▶ 실제로 측정 가능한 바닥 구간 : 약 {n[0]:.3f} m ~ {f[0]:.3f} m 앞')

    # 최소 측정거리 때문에 잘려나가는 근거리
    if near and near[1] < min_range:
        lost = None
        if a_min:
            lost = floor_hit(a_min)
        record(
            FAIL if (centre and centre[1] < min_range) else WARN,
            '근거리 사각지대: 시야 아래쪽이 센서 최소 측정거리보다 가깝다',
            f'화면 최하단 광선의 직선거리 {near[1]:.3f} m < 최소 측정거리 '
            f'{min_range:.2f} m. '
            + (f'약 {lost[0]:.3f} m 앞부터만 측정된다. ' if lost else '')
            + '카메라를 더 높이 달거나, 내림각을 줄이거나, 최소거리가 더 짧은 '
              '센서를 쓰지 않는 한 바로 앞 바닥은 UNKNOWN으로 남는다.')
    elif near:
        record(OK, '근거리 사각지대 없음',
               f'화면 최하단 직선거리 {near[1]:.3f} m >= 최소 측정거리 {min_range:.2f} m')

    if centre and centre[1] < min_range:
        record(FAIL, '중심 시선조차 최소 측정거리 안쪽',
               f'중심 직선거리 {centre[1]:.3f} m < {min_range:.2f} m. '
               '이 장착 자세로는 바닥 지도가 거의 비어 있게 된다.')

    if base_link_height_m is not None:
        body_z = height_m - base_link_height_m
        print('\n=== base_link 기준 장착 z ===')
        print(f'  바닥 -> 렌즈           : {height_m:.4f} m  (사용자 실측)')
        print(f'  바닥 -> base_link 원점 : {base_link_height_m:.4f} m')
        print(f'  ▶ body_translation_z   : {body_z:+.4f} m')
        record(
            WARN if abs(base_link_height_m) > 1e-6 else OK,
            'body_translation_z 는 렌즈 높이와 다른 값이다',
            f'{height_m:.3f} m 를 그대로 body_translation_z 에 넣으면 '
            f'{base_link_height_m:.3f} m 만큼 카메라를 위로 올려버린다. '
            f'올바른 값은 {body_z:+.4f} m 다. '
            'base_link 높이는 로봇에서 직접 확인하라: '
            'ros2 run tf2_ros tf2_echo base_footprint base_link')
        if body_z < 0:
            record(WARN, 'base_link 보다 카메라가 아래에 있다',
                   f'body_translation_z 가 음수({body_z:+.4f} m)다. '
                   '값 자체는 유효하지만 장착 위치를 다시 확인하라.')

    half_h = math.radians(hfov_deg / 2.0)
    if centre:
        width = 2.0 * centre[1] * math.tan(half_h)
        print(f'  중심 거리에서의 대략적 가로 관측 폭 : {width:.3f} m')
    print('  주의: 위 값은 평평한 바닥 + 가림 없음 가정의 기하 계산이다. '
          '실제 관측 범위는 반사율/가림/노이즈에 따라 더 좁다.')


# --------------------------------------------------------------- live check
def live_check(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node('limo_camera_check')
    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST, depth=5)

    depth_msgs, info_msgs = [], []
    node.create_subscription(Image, args.depth_topic, depth_msgs.append, qos)
    node.create_subscription(CameraInfo, args.info_topic, info_msgs.append, qos)
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    print(f'\n=== 라이브 점검 ({args.timeout:.0f}s 수집) ===')
    print(f'  depth : {args.depth_topic}')
    print(f'  info  : {args.info_topic}')

    t0 = time.time()
    while time.time() - t0 < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)

    # --- topic presence + QoS of the actual publishers ---
    for topic, msgs, label in ((args.depth_topic, depth_msgs, 'Depth Image'),
                               (args.info_topic, info_msgs, 'CameraInfo')):
        infos = node.get_publishers_info_by_topic(topic)
        if not infos:
            record(FAIL, f'{label} publisher 없음',
                   f'{topic} 에 publisher가 없다. 카메라 드라이버가 실행 중인지, '
                   'namespace/토픽 이름이 맞는지 확인하라: ros2 topic list')
            continue
        rel = {str(i.qos_profile.reliability).split('.')[-1] for i in infos}
        record(OK, f'{label} publisher {len(infos)}개',
               f'{topic} type={infos[0].topic_type} reliability={sorted(rel)}')
        if 'BEST_EFFORT' in rel:
            record(OK, f'{label} QoS',
                   'publisher가 BEST_EFFORT다. device config에서 '
                   f'{"input_qos" if label.startswith("Depth") else "camera_info_qos"}'
                   ': "sensor" 로 두어야 매칭된다.')

    # --- depth stream sanity ---
    if not depth_msgs:
        record(FAIL, 'Depth 프레임 수신 없음',
               f'{args.timeout:.0f}s 동안 한 프레임도 못 받았다. QoS 불일치이거나 '
               '드라이버가 스트림을 켜지 않았다.')
    else:
        d = depth_msgs[-1]
        hz = len(depth_msgs) / args.timeout
        record(OK, 'Depth 수신', f'{len(depth_msgs)} 프레임 ({hz:.1f} Hz), '
                                 f'{d.width}x{d.height}, encoding={d.encoding}, '
                                 f'step={d.step}, frame_id={d.header.frame_id}')
        if d.encoding in ('16UC1', 'mono16'):
            record(OK, 'Depth 단위', f'{d.encoding} → REP-118 기준 밀리미터, 0=무효')
        elif d.encoding == '32FC1':
            record(OK, 'Depth 단위', '32FC1 → REP-118 기준 미터, 0/NaN/Inf=무효')
        else:
            record(FAIL, 'Depth encoding 미지원',
                   f"'{d.encoding}' 는 terrain_mapper가 거부한다. "
                   '16UC1 / mono16 / 32FC1 만 지원한다.')
        expected = d.width * (2 if d.encoding in ('16UC1', 'mono16') else 4)
        if d.step < expected:
            record(FAIL, 'step 값 이상',
                   f'step={d.step} < width*bytes={expected}')
        if not d.header.frame_id:
            record(FAIL, 'Depth frame_id 비어 있음',
                   'frame_id가 없으면 TF 변환을 할 수 없어 프레임이 전부 버려진다.')

    # --- camera info sanity ---
    if not info_msgs:
        record(FAIL, 'CameraInfo 수신 없음',
               'CameraInfo 없이는 초점거리를 지어내지 않고 모든 Depth를 버린다. '
               'QoS(best_effort)와 토픽 이름을 확인하라.')
    else:
        ci = info_msgs[-1]
        use_p = ci.p[0] > 1.0 and ci.p[5] > 1.0
        fx, fy = (ci.p[0], ci.p[5]) if use_p else (ci.k[0], ci.k[4])
        cx, cy = (ci.p[2], ci.p[6]) if use_p else (ci.k[2], ci.k[5])
        record(OK, 'CameraInfo 수신',
               f'{ci.width}x{ci.height} fx={fx:.2f} fy={fy:.2f} '
               f'cx={cx:.2f} cy={cy:.2f} source={"P" if use_p else "K"} '
               f'frame_id={ci.header.frame_id}')
        if fx <= 1.0 or fy <= 1.0:
            record(FAIL, 'CameraInfo 초점거리 비정상', f'fx={fx} fy={fy}')
        if depth_msgs:
            d = depth_msgs[-1]
            if (ci.width, ci.height) != (d.width, d.height):
                record(FAIL, 'CameraInfo 해상도 불일치',
                       f'CameraInfo {ci.width}x{ci.height} vs Depth {d.width}x{d.height}. '
                       'raw depth와 RGB-aligned depth의 CameraInfo를 섞어 쓰고 있을 수 있다.')
            else:
                record(OK, '해상도 일치', f'{ci.width}x{ci.height}')
            if ci.header.frame_id != d.header.frame_id:
                record(WARN, 'frame_id 불일치',
                       f"Depth '{d.header.frame_id}' vs CameraInfo "
                       f"'{ci.header.frame_id}'. depth_align 설정과 어느 camera_info를 "
                       '구독하는지 확인하라.')
            else:
                record(OK, 'frame_id 일치', d.header.frame_id)
        if any(abs(x) > 1e-9 for x in ci.d):
            record(WARN, 'distortion 계수가 0이 아님',
                   'terrain_mapper는 rectified depth를 가정한 pinhole 투영을 쓴다. '
                   '왜곡이 크면 rectify된 스트림을 쓰거나 오차를 감안하라.')

    # --- TF ---
    optical = args.optical_frame
    if depth_msgs and depth_msgs[-1].header.frame_id:
        optical = depth_msgs[-1].header.frame_id
    for target, source, label in ((args.base_frame, optical, '장착 TF'),
                                  (args.map_frame, args.base_frame, 'odom TF')):
        try:
            import rclpy.time
            tf = tf_buffer.lookup_transform(target, source, rclpy.time.Time())
            t = tf.transform.translation
            record(OK, f'{label} 확인', f'{target} <- {source} '
                                        f'xyz=({t.x:.4f}, {t.y:.4f}, {t.z:.4f})')
        except Exception as exc:   # noqa: BLE001
            lvl = FAIL if label == '장착 TF' else WARN
            record(lvl, f'{label} 없음', f'{target} <- {source} : {exc}')
            if label == '장착 TF':
                # The stock LIMO description names the optical frame
                # `depth_link`, while the astra driver stamps
                # `<camera_name>_depth_optical_frame`. If the URDF frame is
                # present but the driver's is not, that mismatch IS the bug.
                for urdf_frame in ('depth_link', 'depth_camera_link'):
                    try:
                        import rclpy.time
                        tf_buffer.lookup_transform(
                            target, urdf_frame, rclpy.time.Time())
                    except Exception:  # noqa: BLE001
                        continue
                    record(
                        FAIL, 'URDF 와 드라이버의 frame 이름이 다르다',
                        f"TF 에는 '{urdf_frame}' 가 있는데 드라이버는 "
                        f"'{source}' 로 stamp 한다. 둘을 잇는 경로가 없으므로 "
                        '모든 Depth 프레임이 TF_UNAVAILABLE 로 버려진다. '
                        '드라이버의 camera_name 을 URDF 에 맞추거나, URDF 에 '
                        '실제 optical frame 을 추가하거나, '
                        'publish_mount_tf:=true 로 우리가 발행하라.')
                    break

    node.destroy_node()
    rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--geometry', action='store_true',
                    help='ROS 없이 장착 기하만 계산한다')
    ap.add_argument('--depth-topic', default='/camera/depth/image_raw')
    ap.add_argument('--info-topic', default='/camera/depth/camera_info')
    ap.add_argument('--optical-frame', default='camera_depth_optical_frame')
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--map-frame', default='odom')
    ap.add_argument('--timeout', type=float, default=8.0)
    ap.add_argument('--lens-height', type=float, default=0.20)
    ap.add_argument('--down-deg', type=float, default=30.0)
    ap.add_argument('--hfov-deg', type=float, default=58.4,
                    help='센서 데이터시트 값으로 바꿔라. 기본값은 예시일 뿐이다.')
    ap.add_argument('--vfov-deg', type=float, default=45.5,
                    help='센서 데이터시트 값으로 바꿔라. 기본값은 예시일 뿐이다.')
    ap.add_argument('--min-range', type=float, default=0.60,
                    help='센서 최소 측정거리. 실제 값으로 바꿔라.')
    ap.add_argument('--max-range', type=float, default=4.00)
    ap.add_argument(
        '--base-link-height', type=float, default=0.150,
        help='바닥에서 base_link 원점까지 높이. 기본값 0.150 은 이 저장소의 '
             'limo_description URDF 에서 실측한 값이다 '
             '(base_footprint -> base_link z=0.15). 로봇에서 확인하라.')
    args = ap.parse_args()

    geometry_report(args.lens_height, args.down_deg, args.hfov_deg,
                    args.vfov_deg, args.min_range, args.max_range,
                    args.base_link_height)
    if not args.geometry:
        live_check(args)

    print('\n=== 요약 ===')
    n_fail = sum(1 for lv, _, _ in _results if lv == FAIL)
    n_warn = sum(1 for lv, _, _ in _results if lv == WARN)
    for lv, title, _ in _results:
        if lv != OK:
            print(f'  [{lv}] {title}')
    print(f'  FAIL {n_fail} / WARN {n_warn} / 총 {len(_results)} 항목')
    if n_fail:
        print('  ▶ FAIL 항목을 해결하기 전에는 실장비 지도 결과를 신뢰하지 마라.')
    return 1 if n_fail else 0


if __name__ == '__main__':
    sys.exit(main())
