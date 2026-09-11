#!/usr/bin/env python3
# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""
Measure what this configuration can and cannot detect.

Runs the real pipeline against synthetic scenes whose feature sizes are swept,
and reports the outcome per size. The point is to replace guesses like "it
should see a small curb" with a measured limit for the CURRENT thresholds,
resolution and mounting.

Everything here is synthetic. The numbers characterise the ALGORITHM and the
configuration, not any real sensor: a real camera adds its own noise, dropouts,
minimum range and calibration error on top.

    ros2 run capstone_bringup characterize.py --sweep step
    ros2 run capstone_bringup characterize.py --sweep slope
    ros2 run capstone_bringup characterize.py --sweep noise
    ros2 run capstone_bringup characterize.py --sweep drop
    ros2 run capstone_bringup characterize.py --sweep all --csv out.csv
"""

import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

CLEAR, CAUTION, BLOCKED, UNKNOWN = 0, 50, 100, -1
DOMAIN_ID = os.environ.get('CAPSTONE_TEST_DOMAIN_ID', '78')

WATCHED = ('terrain_mapper', 'camera_mount_tf', 'synthetic_scene_publisher',
           'floor_scene_publisher', 'person_scene_publisher',
           'floor_camera_mount_tf', 'person_camera_mount_tf',
           'person_camera_true_mount_tf')


class Collector(Node):
    """Collects one run's outputs."""

    def __init__(self):
        """Subscribe to the mapper's outputs."""
        super().__init__('characterize_collector')
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.grids, self.diags, self.clouds = [], [], []
        self.create_subscription(
            OccupancyGrid, '/terrain/traversability', self.grids.append, qos)
        self.create_subscription(
            DiagnosticArray, '/terrain/diagnostics', self.diags.append, qos)
        self.create_subscription(
            PointCloud2, '/terrain/elevation_cloud', self.clouds.append, qos)

    def reset(self):
        """Drop everything collected so far."""
        self.grids.clear()
        self.diags.clear()
        self.clouds.clear()


def wait_clean(collector, timeout=20.0):
    """Block until no node from a previous run is left in the graph."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
        if not [n for n in WATCHED if n in set(collector.get_node_names())]:
            for _ in range(10):
                rclpy.spin_once(collector, timeout_sec=0.05)
            collector.reset()
            return True
    return False


def run(collector, args_list, settle=9.0, launch='synthetic_demo.launch.py'):
    """Launch the pipeline, collect for `settle` seconds, tear it down."""
    wait_clean(collector)
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    proc = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', launch] + args_list,
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    collector.reset()
    deadline = time.time() + settle
    try:
        while time.time() < deadline:
            rclpy.spin_once(collector, timeout_sec=0.1)
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=12)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass
    for _ in range(15):
        rclpy.spin_once(collector, timeout_sec=0.05)
    return snapshot(collector)


def snapshot(collector):
    """Reduce the collected messages to the numbers the sweeps care about."""
    out = {'grids': len(collector.grids), 'clear': 0, 'caution': 0,
           'blocked': 0, 'unknown': 0, 'max_step_m': float('nan'),
           'max_slope_deg': float('nan'), 'mean_slope_deg': float('nan'),
           'max_rough_m': float('nan'), 'min_z': float('nan'),
           'max_z': float('nan'), 'cells': 0}
    if collector.grids:
        data = collector.grids[-1].data
        out['clear'] = sum(1 for v in data if v == CLEAR)
        out['caution'] = sum(1 for v in data if v == CAUTION)
        out['blocked'] = sum(1 for v in data if v == BLOCKED)
        out['unknown'] = sum(1 for v in data if v == UNKNOWN)
    if collector.clouds:
        pts = list(point_cloud2.read_points(
            collector.clouds[-1],
            field_names=('z', 'slope_deg', 'roughness_m', 'step_m'),
            skip_nans=False))
        zs = [float(p[0]) for p in pts if not math.isnan(float(p[0]))]
        sl = [float(p[1]) for p in pts if not math.isnan(float(p[1]))]
        ro = [float(p[2]) for p in pts if not math.isnan(float(p[2]))]
        st = [float(p[3]) for p in pts if not math.isnan(float(p[3]))]
        out['cells'] = len(zs)
        if zs:
            out['min_z'], out['max_z'] = min(zs), max(zs)
        if sl:
            out['max_slope_deg'] = max(sl)
            out['mean_slope_deg'] = sum(sl) / len(sl)
        if ro:
            out['max_rough_m'] = max(ro)
        if st:
            out['max_step_m'] = max(st)
    if collector.diags:
        vals = {kv.key: kv.value for kv in collector.diags[-1].status[0].values}
        out['last_status'] = vals.get('last_status', '?')
    return out


def sweep_step(collector, rows):
    """How small a step is still flagged?"""
    print('\n=== 단차 감지 한계 (step_up, 무노이즈) ===')
    print('  임계값: caution_step 0.020 m, max_step 0.040 m')
    print(f"{'실제 단차':>9s} {'측정 max_step':>13s} {'CAUTION':>8s} {'BLOCKED':>8s}  판정")
    for h in (0.005, 0.010, 0.015, 0.020, 0.030, 0.040, 0.050, 0.060, 0.080, 0.100):
        r = run(collector, ['scene:=step_up', f'step_height_m:={h}'])
        verdict = ('BLOCKED' if r['blocked'] > 0
                   else 'CAUTION' if r['caution'] > 0 else '감지 안 됨')
        print(f"{h:9.3f} {r['max_step_m']:13.4f} {r['caution']:8d} "
              f"{r['blocked']:8d}  {verdict}")
        rows.append(dict(sweep='step', value=h, **r))


def sweep_slope(collector, rows):
    """How accurately is a known ramp recovered?"""
    print('\n=== 경사 추정 정확도 (ramp, 무노이즈) ===')
    print('  임계값: caution_slope 10 deg, max_slope 20 deg')
    print(f"{'실제 경사':>9s} {'측정 max':>10s} {'오차':>8s} {'CAUTION':>8s} "
          f"{'BLOCKED':>8s} {'max_rough':>10s}")
    for deg in (0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0):
        r = run(collector, ['scene:=ramp', f'ramp_slope_deg:={deg}'])
        err = r['max_slope_deg'] - deg if not math.isnan(r['max_slope_deg']) else float('nan')
        print(f"{deg:9.1f} {r['max_slope_deg']:10.3f} {err:+8.3f} "
              f"{r['caution']:8d} {r['blocked']:8d} {r['max_rough_m']:10.4f}")
        rows.append(dict(sweep='slope', value=deg, **r))


def sweep_noise(collector, rows):
    """At what depth noise does a flat floor start producing false alarms?"""
    print('\n=== 노이즈 내성 (flat, 오탐이 나오면 안 됨) ===')
    print(f"{'노이즈 sigma':>12s} {'CLEAR':>7s} {'CAUTION':>8s} {'BLOCKED':>8s} "
          f"{'max_slope':>10s} {'max_rough':>10s}  판정")
    for sd in (0.0, 0.002, 0.005, 0.010, 0.015, 0.020, 0.030):
        r = run(collector, ['scene:=flat', f'depth_noise_std_m:={sd}'])
        verdict = ('오탐 BLOCKED' if r['blocked'] > 0
                   else '오탐 CAUTION' if r['caution'] > 0 else 'OK')
        print(f"{sd:12.3f} {r['clear']:7d} {r['caution']:8d} {r['blocked']:8d} "
              f"{r['max_slope_deg']:10.3f} {r['max_rough_m']:10.4f}  {verdict}")
        rows.append(dict(sweep='noise', value=sd, **r))


def sweep_drop(collector, rows):
    """How is a descending step reported as it deepens?"""
    print('\n=== 내려가는 단차 (drop_off) ===')
    print('  가장자리 뒤는 물리적으로 가려지므로 UNKNOWN이 정답이다')
    print(f"{'실제 낙차':>9s} {'측정 min_z':>11s} {'UNKNOWN':>8s} {'BLOCKED':>8s} "
          f"{'관측셀':>7s}")
    for d in (0.02, 0.05, 0.10, 0.20, 0.40):
        r = run(collector, ['scene:=drop_off', f'drop_depth_m:={d}'])
        print(f"{d:9.3f} {r['min_z']:11.4f} {r['unknown']:8d} {r['blocked']:8d} "
              f"{r['cells']:7d}")
        rows.append(dict(sweep='drop', value=d, **r))


def sweep_post(collector, rows):
    """How thin an obstacle survives the grid?"""
    print('\n=== 좁은 장애물 (post, 높이 0.12 m 고정) ===')
    print('  셀 크기 0.05 m. 셀보다 얇은 물체는 셀 평균에 묻힐 수 있다')
    print(f"{'기둥 폭':>8s} {'측정 max_z':>11s} {'CAUTION':>8s} {'BLOCKED':>8s}  판정")
    for w in (0.02, 0.03, 0.05, 0.08, 0.12):
        r = run(collector, ['scene:=post', f'post_width_m:={w}'])
        verdict = ('BLOCKED' if r['blocked'] > 0
                   else 'CAUTION' if r['caution'] > 0 else '감지 안 됨')
        print(f"{w:8.3f} {r['max_z']:11.4f} {r['caution']:8d} {r['blocked']:8d}  "
              f"{verdict}")
        rows.append(dict(sweep='post', value=w, **r))


def sweep_resolution(collector, rows):
    """Does a finer grid resolve smaller steps?"""
    print('\n=== 셀 해상도 x 단차 (step_up, 무노이즈) ===')
    print('  더 작은 셀은 경계를 덜 뭉개지만, 셀당 점 수가 줄어 관측 요건을 못 채울 수 있다')
    header = f"{'해상도':>7s}"
    steps = (0.02, 0.03, 0.04, 0.05, 0.06)
    for h in steps:
        header += f"{h*1000:8.0f}mm"
    print(header + '   (판정: -=없음 C=CAUTION B=BLOCKED)')
    for res in (0.020, 0.025, 0.035, 0.050, 0.075):
        line = f"{res:7.3f}"
        for h in steps:
            r = run(collector, ['scene:=step_up', f'step_height_m:={h}',
                                f'map_resolution:={res}'])
            mark = 'B' if r['blocked'] > 0 else ('C' if r['caution'] > 0 else '-')
            if r['cells'] == 0:
                mark = 'x'   # nothing observed at all
            line += f"{mark:>10s}"
            rows.append(dict(sweep='resolution', value=res, step=h, **r))
        print(line)
    print("  x = 관측 셀 0개 (해상도가 너무 고와 min_observations를 못 채움)")


def sweep_extrinsic(collector, rows):
    """How precisely must the two cameras' mounts be measured?"""
    print('\n=== 두 카메라 장착 오차 허용 한계 (flat, 무노이즈) ===')
    print('  사람 카메라의 BELIEVED 높이에만 오차를 주입한다. 평평한 바닥이므로')
    print('  여기서 나오는 CAUTION/BLOCKED는 전부 가짜다.')
    print(f"{'주입 오차':>9s} {'측정 max_step':>13s} {'CLEAR':>7s} {'CAUTION':>8s} "
          f"{'BLOCKED':>8s}  판정")
    for e in (0.0, 0.005, 0.010, 0.020, 0.030, 0.040, 0.060, 0.080):
        r = run(collector,
                ['scene:=flat', f'person_z_error_m:={e}'],
                settle=11.0, launch='synthetic_dual_demo.launch.py')
        verdict = ('가짜 BLOCKED' if r['blocked'] > 0
                   else '가짜 CAUTION' if r['caution'] > 0 else 'OK')
        print(f"{e:9.3f} {r['max_step_m']:13.4f} {r['clear']:7d} "
              f"{r['caution']:8d} {r['blocked']:8d}  {verdict}")
        rows.append(dict(sweep='extrinsic', value=e, **r))
    print('  ▶ 이 표가 "장착을 몇 mm까지 정확히 재야 하는가"의 답이다.')


def sweep_min_depth(collector, rows):
    """What does a realistic minimum measuring distance cost in coverage?"""
    print('\n=== 센서 최소 측정거리가 커버리지에 미치는 영향 (flat, 카메라 1대) ===')
    print(f"{'min_depth':>10s} {'관측 셀':>8s} {'CLEAR':>7s} {'UNKNOWN':>8s}  손실")
    base = None
    for md in (0.10, 0.30, 0.45, 0.60, 0.80, 1.00):
        r = run(collector, ['scene:=flat', f'min_depth_m:={md}'])
        if base is None:
            base = max(1, r['cells'])
        loss = 100.0 * (1.0 - r['cells'] / base)
        print(f"{md:10.2f} {r['cells']:8d} {r['clear']:7d} {r['unknown']:8d}  "
              f"{loss:5.1f}%")
        rows.append(dict(sweep='min_depth', value=md, **r))
    print('  ▶ 바닥용 카메라(0.20 m / 30도)는 최소거리가 커질수록 근거리를 통째로 잃는다.')


def sweep_dual_coverage(collector, rows):
    """How much floor does the forward camera recover at realistic min range?"""
    print('\n=== 사람용 카메라가 되살리는 바닥 커버리지 (flat) ===')
    print('  바닥용 0.20 m/30도 는 최소 측정거리에 근거리를 잃는다.')
    print('  사람용 0.30 m/정면 은 0.72 m부터 보기 시작해 제약을 덜 받는다.')
    print(f"{'min_depth':>10s} {'1대 셀':>8s} {'2대 셀':>8s} {'증가':>8s} "
          f"{'증가율':>8s}")
    for md in (0.10, 0.30, 0.45, 0.60, 0.80):
        one = run(collector,
                  ['scene:=flat', 'enable_person_camera:=false',
                   f'min_depth_m:={md}'],
                  settle=11.0, launch='synthetic_dual_demo.launch.py')
        two = run(collector,
                  ['scene:=flat', 'enable_person_camera:=true',
                   f'min_depth_m:={md}'],
                  settle=11.0, launch='synthetic_dual_demo.launch.py')
        gain = two['cells'] - one['cells']
        pct = (100.0 * gain / one['cells']) if one['cells'] else float('nan')
        print(f"{md:10.2f} {one['cells']:8d} {two['cells']:8d} {gain:+8d} "
              f"{pct:+7.1f}%")
        rows.append(dict(sweep='dual_coverage', value=md,
                         cells_one=one['cells'], **two))
    print('  ▶ 최소 측정거리가 클수록 두 번째 카메라의 값어치가 커진다.')


SWEEPS = {
    'step': sweep_step,
    'slope': sweep_slope,
    'noise': sweep_noise,
    'drop': sweep_drop,
    'post': sweep_post,
    'resolution': sweep_resolution,
    'extrinsic': sweep_extrinsic,
    'min_depth': sweep_min_depth,
    'dual_coverage': sweep_dual_coverage,
}


def main():
    """Run the requested sweeps."""
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sweep', default='all',
                    help='step | slope | noise | drop | post | all')
    ap.add_argument('--csv', default=None)
    args = ap.parse_args()

    names = list(SWEEPS) if args.sweep == 'all' else args.sweep.split(',')
    for n in names:
        if n not in SWEEPS:
            print(f'unknown sweep {n!r}; choose from {list(SWEEPS)}', file=sys.stderr)
            return 2

    os.environ['ROS_DOMAIN_ID'] = DOMAIN_ID
    rclpy.init()
    collector = Collector()
    rows = []
    started = time.time()
    try:
        for n in names:
            SWEEPS[n](collector, rows)
    finally:
        collector.destroy_node()
        rclpy.shutdown()

    print(f'\n총 {len(rows)}회 실행, {time.time() - started:.0f}s')
    print('주의: 합성 입력 기준이다. 실제 센서의 노이즈·드롭아웃·최소 측정거리·'
          '보정 오차가 여기에 더해진다.')
    if args.csv:
        with open(args.csv, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=sorted(
                {k for r in rows for k in r}))
            w.writeheader()
            w.writerows(rows)
        print(f'CSV: {args.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
