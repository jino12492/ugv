#!/usr/bin/env python3
# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""
Measure each camera's mount error against a flat floor, and their disagreement.

THE IDEA: park the robot on flat, empty ground. Every camera that can see the
floor should reconstruct it as the plane z = 0 with an upward normal, in a
gravity-aligned reference frame. Anything else is mount error. With two
cameras you additionally get their relative error for free, which is what
matters when both feed one map.

WHAT THIS IS NOT: it is not a full extrinsic calibration. It observes a single
plane, so it can only recover the components a plane constrains -- height, and
tilt about the two horizontal axes. It cannot recover the along-floor
translation (x, y) or yaw. Those still need a measurement or a target-based
calibration.

Read-only: it subscribes, computes and prints. It starts no driver, publishes
nothing and sends no motion command.

    ros2 run capstone_bringup dual_camera_calib_check.py
    ros2 run capstone_bringup dual_camera_calib_check.py \
        --cameras floor person --seconds 8
"""

import argparse
import json
import math
import sys

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
import rclpy.time

from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

DEFAULTS = {
    'floor': {
        'depth': '/floor_camera/depth/image_raw',
        'info': '/floor_camera/depth/camera_info',
    },
    'person': {
        'depth': '/person_camera/depth/image_raw',
        'info': '/person_camera/depth/camera_info',
    },
}


def quat_to_matrix(x, y, z, w):
    """Build a rotation matrix from a quaternion."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (x * w + y * z), 1 - 2 * (x * x + y * y)],
    ])


class Collector(Node):
    """Collects depth frames and intrinsics for a set of cameras."""

    def __init__(self, cameras, args):
        """Subscribe to every requested camera."""
        super().__init__('dual_camera_calib_check')
        self.args = args
        self.data = {}
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=5)
        for name, topics in cameras.items():
            self.data[name] = {
                'depth': None, 'encoding': '', 'frame': '',
                'intr': None, 'n_frames': 0,
            }
            self.create_subscription(
                Image, topics['depth'],
                lambda m, n=name: self._on_depth(n, m), qos)
            self.create_subscription(
                CameraInfo, topics['info'],
                lambda m, n=name: self._on_info(n, m), qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_info(self, name, msg):
        if msg.p[0] > 1.0 and msg.p[5] > 1.0:
            fx, fy, cx, cy = msg.p[0], msg.p[5], msg.p[2], msg.p[6]
        else:
            fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
        if fx > 1.0 and fy > 1.0:
            self.data[name]['intr'] = (fx, fy, cx, cy, msg.width, msg.height)

    def _on_depth(self, name, msg):
        d = self.data[name]
        d['encoding'] = msg.encoding
        d['frame'] = msg.header.frame_id
        d['n_frames'] += 1
        # REP 118: uint16 is millimetres, float32 is metres. Scale once.
        if msg.encoding in ('16UC1', 'mono16'):
            arr = np.frombuffer(msg.data, dtype=np.uint16)
            scale = 1e-3
        elif msg.encoding == '32FC1':
            arr = np.frombuffer(msg.data, dtype=np.float32)
            scale = 1.0
        else:
            return
        try:
            arr = arr.reshape(msg.height, -1)[:, :msg.width]
        except ValueError:
            return
        d['depth'] = arr.astype(np.float64) * scale
        d['stamp'] = msg.header.stamp


def fit_plane(points):
    """Least-squares fit of z = a*x + b*y + c, with one outlier rejection pass.

    Returns (a, b, c, rms, n_used) or None when the fit is not usable.
    """
    if len(points) < 50:
        return None
    for _ in range(2):
        a_mat = np.column_stack(
            [points[:, 0], points[:, 1], np.ones(len(points))])
        sol, *_ = np.linalg.lstsq(a_mat, points[:, 2], rcond=None)
        resid = points[:, 2] - a_mat @ sol
        rms = float(np.sqrt(np.mean(resid ** 2)))
        keep = np.abs(resid) < max(3.0 * rms, 0.005)
        if keep.sum() < 50 or keep.all():
            break
        points = points[keep]
    return float(sol[0]), float(sol[1]), float(sol[2]), rms, len(points)


def analyse_camera(node, name, args):
    """Project one camera's floor points and fit a plane to them."""
    d = node.data[name]
    if d['depth'] is None:
        return None, f"'{name}': no depth frame received"
    if d['intr'] is None:
        return None, f"'{name}': no usable CameraInfo received"
    if not d['frame']:
        return None, f"'{name}': depth frames carry an empty frame_id"

    try:
        tf = node.tf_buffer.lookup_transform(
            args.reference_frame, d['frame'], rclpy.time.Time())
    except Exception as exc:  # noqa: BLE001
        return None, f"'{name}': no TF {args.reference_frame} <- {d['frame']}: {exc}"

    fx, fy, cx, cy, w, h = d['intr']
    depth = d['depth']
    if depth.shape != (h, w):
        return None, (f"'{name}': depth is {depth.shape[1]}x{depth.shape[0]} but "
                      f'CameraInfo says {w}x{h}; these are different streams')

    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64),
                         np.arange(h, dtype=np.float64))
    step = max(1, args.subsample)
    z = depth[::step, ::step]
    uu = uu[::step, ::step]
    vv = vv[::step, ::step]
    valid = np.isfinite(z) & (z > args.min_depth) & (z < args.max_depth)
    if valid.sum() < 50:
        return None, f"'{name}': only {int(valid.sum())} valid depth pixels"

    zc = z[valid]
    xc = (uu[valid] - cx) * zc / fx
    yc = (vv[valid] - cy) * zc / fy
    pts_opt = np.stack([xc, yc, zc], axis=-1)

    t = tf.transform.translation
    q = tf.transform.rotation
    rot = quat_to_matrix(q.x, q.y, q.z, q.w)
    pts = pts_opt @ rot.T + np.array([t.x, t.y, t.z])

    # The mount angle currently BELIEVED by TF: the optical z axis is the view
    # direction, so how far it dips below the horizon is the down-angle.
    view = rot @ np.array([0.0, 0.0, 1.0])
    believed_down_deg = math.degrees(
        math.asin(max(-1.0, min(1.0, -view[2] / max(1e-9, np.linalg.norm(view))))))
    believed_height = float(t.z)

    # Region of interest: floor in front of the robot only. Excludes walls,
    # people and whatever is behind the machine.
    roi = (
        (pts[:, 0] > args.roi_x_min) & (pts[:, 0] < args.roi_x_max) &
        (np.abs(pts[:, 1]) < args.roi_y_abs) &
        (np.abs(pts[:, 2]) < args.roi_z_abs)
    )
    pts = pts[roi]
    if len(pts) < 50:
        return None, (f"'{name}': only {len(pts)} points fell inside the floor "
                      'ROI; move the robot to open flat ground or widen --roi-*')

    fit = fit_plane(pts)
    if fit is None:
        return None, f"'{name}': plane fit failed"
    a, b, c, rms, n_used = fit

    # Height of the fitted floor at the ROI centre, and its tilt.
    x_ref = 0.5 * (args.roi_x_min + args.roi_x_max)
    z_at_ref = a * x_ref + b * 0.0 + c
    pitch_deg = math.degrees(math.atan(a))   # rise along +x
    roll_deg = math.degrees(math.atan(b))    # rise along +y
    tilt_deg = math.degrees(math.atan(math.sqrt(a * a + b * b)))

    return {
        'name': name, 'a': a, 'b': b, 'c': c, 'rms': rms, 'n': n_used,
        'z_at_ref': z_at_ref, 'x_ref': x_ref,
        'pitch_deg': pitch_deg, 'roll_deg': roll_deg, 'tilt_deg': tilt_deg,
        'frame': d['frame'], 'encoding': d['encoding'], 'frames': d['n_frames'],
        'believed_down_deg': believed_down_deg,
        'believed_height': believed_height,
        'x_min': float(pts[:, 0].min()), 'x_max': float(pts[:, 0].max()),
    }, None


def main():
    """Run the check and print a report."""
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cameras', nargs='+', default=['floor', 'person'])
    ap.add_argument('--depth-topics', nargs='+', default=None,
                    help='override, one per camera, same order as --cameras')
    ap.add_argument('--info-topics', nargs='+', default=None)
    ap.add_argument('--reference-frame', default='odom',
                    help='A GRAVITY-ALIGNED frame whose z=0 is the floor. '
                         'base_footprint is the right choice on a real robot.')
    ap.add_argument('--seconds', type=float, default=6.0)
    ap.add_argument('--subsample', type=int, default=2)
    ap.add_argument('--min-depth', type=float, default=0.1)
    ap.add_argument('--max-depth', type=float, default=4.0)
    ap.add_argument('--roi-x-min', type=float, default=0.30)
    ap.add_argument('--roi-x-max', type=float, default=2.00)
    ap.add_argument('--roi-y-abs', type=float, default=0.60)
    ap.add_argument('--roi-z-abs', type=float, default=0.25,
                    help='Reject anything more than this far from z=0, so '
                         'walls and people do not enter the plane fit.')
    ap.add_argument('--height-tol-m', type=float, default=0.010)
    ap.add_argument('--tilt-tol-deg', type=float, default=1.0)
    ap.add_argument('--json', action='store_true',
                    help='machine-readable output on stdout instead '
                         'of the human report')
    args = ap.parse_args()

    cameras = {}
    for i, name in enumerate(args.cameras):
        depth = (args.depth_topics[i] if args.depth_topics
                 else DEFAULTS.get(name, {}).get('depth'))
        info = (args.info_topics[i] if args.info_topics
                else DEFAULTS.get(name, {}).get('info'))
        if not depth or not info:
            print(f'no default topics for camera {name!r}; pass --depth-topics '
                  'and --info-topics', file=sys.stderr)
            return 2
        cameras[name] = {'depth': depth, 'info': info}

    rclpy.init()
    node = Collector(cameras, args)
    if not args.json:
        print(f'collecting for {args.seconds:.1f}s in frame '
              f'{args.reference_frame!r} ...')
    import time
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)

    results, problems = [], []
    for name in cameras:
        res, err = analyse_camera(node, name, args)
        (results.append(res) if res else problems.append(err))

    node.destroy_node()
    rclpy.shutdown()

    if args.json:
        payload = {
            'reference_frame': args.reference_frame,
            'height_tol_m': args.height_tol_m,
            'tilt_tol_deg': args.tilt_tol_deg,
            'cameras': [
                dict(
                    r,
                    corrected_down_angle_deg=r['believed_down_deg'] + r['pitch_deg'],
                    corrected_body_z_m=r['believed_height'] - r['z_at_ref'],
                    height_ok=abs(r['z_at_ref']) <= args.height_tol_m,
                    tilt_ok=r['tilt_deg'] <= args.tilt_tol_deg,
                )
                for r in results
            ],
            'problems': problems,
        }
        if len(results) >= 2:
            payload['pairs'] = [
                {
                    'a': results[i]['name'], 'b': results[j]['name'],
                    'delta_z_m': results[j]['z_at_ref'] - results[i]['z_at_ref'],
                    'delta_pitch_deg': results[j]['pitch_deg'] - results[i]['pitch_deg'],
                    'delta_roll_deg': results[j]['roll_deg'] - results[i]['roll_deg'],
                }
                for i in range(len(results)) for j in range(i + 1, len(results))
            ]
        print(json.dumps(payload, indent=2))
        bad = [r for r in results
               if abs(r['z_at_ref']) > args.height_tol_m
               or r['tilt_deg'] > args.tilt_tol_deg]
        return 1 if (problems or not results or bad) else 0

    print('\n=== 카메라별 바닥 평면 적합 ===')
    print('  기준: 평평한 바닥 위, 기준 프레임의 z=0 평면이 정답이다.')
    for r in results:
        print(f"\n  [{r['name']}]  frame={r['frame']}  encoding={r['encoding']}  "
              f"frames={r['frames']}")
        print(f"    적합 점 수      : {r['n']}  "
              f"(x {r['x_min']:.2f} ~ {r['x_max']:.2f} m)")
        print(f"    바닥 높이 @x={r['x_ref']:.2f} : {r['z_at_ref']:+.4f} m   "
              f"(정답 0)")
        print(f"    기울기          : pitch {r['pitch_deg']:+.3f}°  "
              f"roll {r['roll_deg']:+.3f}°  총 {r['tilt_deg']:.3f}°")
        print(f"    평면 잔차 RMS   : {r['rms']*1000:.2f} mm")

        ok_h = abs(r['z_at_ref']) <= args.height_tol_m
        ok_t = r['tilt_deg'] <= args.tilt_tol_deg
        if ok_h and ok_t:
            print('    ▶ OK: 이 카메라의 장착값은 바닥 평면과 일치한다.')
        if not ok_t:
            # Sign validated by injection in the synthetic two-camera rig:
            # a believed down-angle that is 2.0 deg too large produced a
            # fitted pitch of exactly -2.000 deg, and -1.5 deg produced
            # +1.500 deg. So the correction is simply an addition.
            corrected = r['believed_down_deg'] + r['pitch_deg']
            print(f"    ▶ 기울기 오차 {r['tilt_deg']:.3f}° "
                  f"(pitch {r['pitch_deg']:+.3f}°)")
            print(f"       현재 TF가 믿는 내림각 : "
                  f"{r['believed_down_deg']:.3f}°")
            print(f"       보정값               : "
                  f"mount_down_angle_deg = {corrected:.3f}°")
            print('       (관계식 fitted_pitch = -(장착각 오차) 는 합성 장비에 '
                  '오차를 주입해 확인했다: +2.0° -> -2.000°, -1.5° -> +1.500°)')
        if not ok_h:
            print(f"    ▶ 높이 오차 {r['z_at_ref']:+.4f} m: "
                  f"body_translation_z 를 {-r['z_at_ref']:+.4f} m 만큼 "
                  f"보정하라 (현재 TF값 {r['believed_height']:+.4f} m -> "
                  f"{r['believed_height'] - r['z_at_ref']:+.4f} m).")
        if not ok_t and not ok_h:
            print('    ▶ 순서 주의: 각도 오차는 높이 판독값도 함께 틀어지게 '
                  '만든다. 각도를 먼저 고치고 이 도구를 다시 돌린 다음, '
                  '그때 남은 높이 오차를 보정하라.')

    if len(results) >= 2:
        print('\n=== 카메라 간 상대 오차 (한 지도에 융합할 때 중요한 값) ===')
        for i in range(len(results)):
            for j in range(i + 1, len(results)):
                p, q = results[i], results[j]
                dz = q['z_at_ref'] - p['z_at_ref']
                dp = q['pitch_deg'] - p['pitch_deg']
                dr = q['roll_deg'] - p['roll_deg']
                print(f"  {p['name']} vs {q['name']}:")
                print(f"    높이 불일치 : {dz:+.4f} m")
                print(f"    pitch 차이  : {dp:+.3f}°     roll 차이 : {dr:+.3f}°")
                if abs(dz) > args.height_tol_m:
                    print(f'    ▶ 두 카메라가 같은 바닥을 {abs(dz)*1000:.1f} mm '
                          '다르게 본다. 겹치는 구간에서 가짜 단차로 나타나며, '
                          'max_step_m 임계값과 직접 비교해 보라.')
                else:
                    print('    ▶ 높이 일치 (허용 오차 이내)')
                if max(abs(dp), abs(dr)) > args.tilt_tol_deg:
                    print('    ▶ 기울기 불일치: 융합 지도의 경사 판정이 '
                          '구간마다 달라진다.')

    if problems:
        print('\n=== 확인 실패 ===')
        for pmsg in problems:
            print(f'  [FAIL] {pmsg}')

    print('\n=== 이 도구가 알 수 없는 것 ===')
    print('  * 바닥을 따라가는 x / y 이동과 yaw. 평면 하나로는 구속되지 않는다.')
    print('  * 기준 프레임 자체가 틀렸다면 모든 카메라가 똑같이 틀리게 나온다.')
    print('  * 바닥이 실제로 평평하다는 전제. 기울어진 바닥에서 돌리지 마라.')

    if problems or not results:
        return 1
    bad = [r for r in results
           if abs(r['z_at_ref']) > args.height_tol_m
           or r['tilt_deg'] > args.tilt_tol_deg]
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
