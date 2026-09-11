#!/usr/bin/env python3
# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""End-to-end synthetic integration test: no robot, no camera, no bag.

Every case below drives REAL nodes. Synthetic depth images and a CameraInfo are
published, they travel through the actual projection / TF / mapping / analysis
code in terrain_mapper, and the assertions are made on what terrain_mapper
publishes. Nothing here republishes a pre-computed answer map.

Thresholds are fixed in TEST_CASES before the run and are not tuned to fit an
observed result. Where a bound is loose, the reason is stated inline.

Run:
    ros2 run capstone_bringup synthetic_integration_test.py
    ros2 run capstone_bringup synthetic_integration_test.py --only flat_float32
"""

import argparse
import json
import math
import os
import shutil
import tempfile
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image, PointCloud2
from vision_msgs.msg import Detection2DArray, Detection3DArray
from sensor_msgs_py import point_cloud2

CLEAR, CAUTION, BLOCKED, UNKNOWN = 0, 50, 100, -1

# Isolate this test from anything else on the network.
DOMAIN_ID = os.environ.get('CAPSTONE_TEST_DOMAIN_ID', '77')


class Collector(Node):
    """Collects the mapper's outputs for a fixed window."""

    def __init__(self):
        super().__init__('synthetic_integration_collector')
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.grids = []
        self.diags = []
        self.clouds = []
        self.detections = []
        self.person_diags = []
        self.person_images = []
        self.detections_3d = []
        self.create_subscription(
            OccupancyGrid, '/terrain/traversability', self.grids.append, qos)
        self.create_subscription(
            DiagnosticArray, '/terrain/diagnostics', self.diags.append, qos)
        self.create_subscription(
            PointCloud2, '/terrain/elevation_cloud', self.clouds.append, qos)
        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(
            Detection2DArray, '/perception/person/detections',
            self.detections.append, 10)
        self.create_subscription(
            DiagnosticArray, '/perception/person/diagnostics',
            self.person_diags.append, 10)
        self.create_subscription(
            Image, '/person_camera/image_raw', self.person_images.append, sensor_qos)
        self.create_subscription(
            Detection3DArray, '/perception/person/detections_3d',
            self.detections_3d.append, 10)

    def reset(self):
        self.grids.clear()
        self.diags.clear()
        self.clouds.clear()
        self.detections.clear()
        self.person_diags.clear()
        self.person_images.clear()
        self.detections_3d.clear()


class Result:
    """Whatever the pipeline produced during one case."""

    def __init__(self, grids, diags, clouds, stdout,
                 detections=None, person_diags=None, person_images=None,
                 detections_3d=None):
        self.grids = grids
        self.diags = diags
        self.clouds = clouds
        self.stdout = stdout
        self.detections = detections or []
        self.person_diags = person_diags or []
        self.person_images = person_images or []
        self.detections_3d = detections_3d or []

    def person_diag_values(self):
        if not self.person_diags:
            return {}
        status = self.person_diags[-1].status[0]
        return {kv.key: kv.value for kv in status.values}

    def person_diag_level(self):
        if not self.person_diags:
            return None
        return self.person_diags[-1].status[0].level

    def max_count_over_time(self, value):
        """Largest number of cells with `value` seen in ANY published grid."""
        best = 0
        for g in self.grids:
            best = max(best, sum(1 for v in g.data if v == value))
        return best

    def grid_origins(self):
        return [(g.info.origin.position.x, g.info.origin.position.y)
                for g in self.grids]

    @property
    def last_grid(self):
        return self.grids[-1] if self.grids else None

    def counts(self):
        g = self.last_grid
        if g is None:
            return {}
        out = {CLEAR: 0, CAUTION: 0, BLOCKED: 0, UNKNOWN: 0}
        for v in g.data:
            out[v] = out.get(v, 0) + 1
        return out

    def diag_values(self):
        if not self.diags:
            return {}
        status = self.diags[-1].status[0]
        return {kv.key: kv.value for kv in status.values}

    def cloud_fields(self, name):
        if not self.clouds:
            return []
        pts = point_cloud2.read_points(
            self.clouds[-1], field_names=(name,), skip_nans=False)
        return [float(p[0]) for p in pts]


def run_case(collector, launch_args, settle_sec, extra_env=None,
             launch_file='synthetic_demo.launch.py'):
    """Launch the pipeline, collect for `settle_sec`, then tear it down."""
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    if extra_env:
        env.update(extra_env)

    cmd = ['ros2', 'launch', 'capstone_bringup', launch_file] + launch_args
    proc = subprocess.Popen(
        cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, start_new_session=True)

    collector.reset()
    deadline = time.time() + settle_sec
    try:
        while time.time() < deadline:
            rclpy.spin_once(collector, timeout_sec=0.1)
    finally:
        # Kill the whole process group: `ros2 launch` spawns children.
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                proc.wait(timeout=5)
            except Exception:  # noqa: BLE001
                pass
        stdout = proc.stdout.read() if proc.stdout else ''
        if proc.stdout:
            proc.stdout.close()

    # Drain anything still queued.
    for _ in range(20):
        rclpy.spin_once(collector, timeout_sec=0.05)

    return Result(list(collector.grids), list(collector.diags),
                  list(collector.clouds), stdout)


# Nodes any case may start. A case must never begin while one of these is still
# alive from the previous case: a leftover mapper or scene publisher shares the
# domain and silently changes what the next case measures.
WATCHED_NODES = (
    'terrain_mapper',
    'camera_mount_tf',
    'floor_camera_mount_tf',
    'person_camera_mount_tf',
    'person_camera_true_mount_tf',
    'synthetic_scene_publisher',
    'floor_scene_publisher',
    'person_scene_publisher',
    'synthetic_image_publisher',
    'person_detector',
    # rosbag2's own nodes matter as much as ours: a leftover player keeps
    # publishing /clock, and a stray /clock publisher silently corrupts every
    # later case that runs with use_sim_time.
    'rosbag2_player',
    'rosbag2_recorder',
)


def wait_for_no_clock_publisher(collector, timeout=15.0):
    """Block until nothing is publishing /clock.

    A case that replays a bag with --clock must be the only source of sim time.
    A player left over from an earlier case makes time jump unpredictably and
    was the cause of a genuinely confusing intermittent failure.
    """
    deadline = time.time() + timeout
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
        if not collector.get_publishers_info_by_topic('/clock'):
            return True
    return False


def wait_for_clean_graph(collector, timeout=20.0):
    """Block until no node from a previous case is left in the ROS graph.

    Returns (clean, leftovers). Cases used to fail spuriously because a
    previous launch had not finished dying yet, so this gate is what makes the
    suite's results mean anything.
    """
    deadline = time.time() + timeout
    leftovers = []
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
        names = set(collector.get_node_names())
        leftovers = [n for n in WATCHED_NODES if n in names]
        if not leftovers:
            # Drain anything those nodes published before they exited.
            for _ in range(10):
                rclpy.spin_once(collector, timeout_sec=0.05)
            collector.reset()
            return True, []
    return False, leftovers


def _stop(proc):
    """SIGINT the whole process group, escalating to SIGKILL."""
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=15)
    except Exception:  # noqa: BLE001
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=5)
        except Exception:  # noqa: BLE001
            pass


# ---------------------------------------------------------------- assertions
def check(cond, msg, failures):
    if not cond:
        failures.append(msg)


def assert_flat(res, failures, label):
    c = res.counts()
    check(res.last_grid is not None, f'{label}: no traversability grid published', failures)
    if res.last_grid is None:
        return
    check(c.get(CLEAR, 0) > 50,
          f'{label}: expected >50 CLEAR cells on a flat floor, got {c.get(CLEAR, 0)}',
          failures)
    check(c.get(BLOCKED, 0) == 0,
          f'{label}: flat floor must produce no BLOCKED cells, got {c.get(BLOCKED, 0)}',
          failures)
    slopes = [s for s in res.cloud_fields('slope_deg') if not math.isnan(s)]
    check(bool(slopes), f'{label}: elevation cloud carried no slope values', failures)
    if slopes:
        worst = max(slopes)
        # Loose bound on purpose: cell heights are rasterised means of ray-cast
        # samples, so the slope of a perfectly flat floor is not exactly zero.
        check(worst < 3.0,
              f'{label}: max slope on a flat floor was {worst:.3f} deg, expected < 3.0',
              failures)
    heights = [h for h in res.cloud_fields('z') if not math.isnan(h)]
    if heights:
        check(max(abs(h) for h in heights) < 0.02,
              f'{label}: flat floor heights deviated by '
              f'{max(abs(h) for h in heights):.4f} m, expected < 0.02',
              failures)


def assert_has_blocked(res, failures, label, minimum=3):
    c = res.counts()
    check(c.get(BLOCKED, 0) >= minimum,
          f'{label}: expected >= {minimum} BLOCKED cells, got {c.get(BLOCKED, 0)}',
          failures)


def assert_no_free_space_invention(res, failures, label, min_unknown=20):
    c = res.counts()
    check(c.get(UNKNOWN, 0) >= min_unknown,
          f'{label}: expected >= {min_unknown} UNKNOWN cells, got {c.get(UNKNOWN, 0)}',
          failures)


def assert_descends(res, failures, label):
    heights = [h for h in res.cloud_fields('z') if not math.isnan(h)]
    check(bool(heights), f'{label}: no heights published', failures)
    if heights:
        check(min(heights) < -0.05,
              f'{label}: expected an observed height below -0.05 m, '
              f'min was {min(heights):.4f}',
              failures)


def assert_status(res, failures, label, expected):
    d = res.diag_values()
    got = d.get('last_status', '<none>')
    check(got == expected,
          f'{label}: expected last_status={expected!r}, got {got!r}', failures)


# ---------------------------------------------------------------- test cases
def case_flat_float32(collector, failures):
    res = run_case(collector, ['scene:=flat', 'depth_encoding:=32FC1'], 9.0)
    assert_flat(res, failures, 'flat_float32')
    assert_status(res, failures, 'flat_float32', 'OK')
    return res


def case_flat_uint16(collector, failures):
    res = run_case(collector, ['scene:=flat', 'depth_encoding:=16UC1'], 9.0)
    assert_flat(res, failures, 'flat_uint16')
    return res


def case_unit_equivalence(collector, failures, cached):
    """The same scene in mm and in m must produce the same map."""
    a, b = cached.get('flat_float32'), cached.get('flat_uint16')
    if not a or not b or a.last_grid is None or b.last_grid is None:
        failures.append('unit_equivalence: missing one of the two flat runs')
        return None
    ca, cb = a.counts(), b.counts()
    for key, name in ((CLEAR, 'CLEAR'), (BLOCKED, 'BLOCKED')):
        # 1 mm quantisation can move a handful of border cells; anything larger
        # means the two encodings are not being scaled identically.
        delta = abs(ca.get(key, 0) - cb.get(key, 0))
        check(delta <= 10,
              f'unit_equivalence: {name} count differs by {delta} between '
              f'16UC1 ({cb.get(key, 0)}) and 32FC1 ({ca.get(key, 0)})',
              failures)
    ha = [h for h in a.cloud_fields('z') if not math.isnan(h)]
    hb = [h for h in b.cloud_fields('z') if not math.isnan(h)]
    if ha and hb:
        check(abs(sum(ha) / len(ha) - sum(hb) / len(hb)) < 0.005,
              'unit_equivalence: mean heights differ by more than 5 mm', failures)
    return None


def case_ramp(collector, failures):
    res = run_case(collector, ['scene:=ramp'], 9.0)
    slopes = [s for s in res.cloud_fields('slope_deg') if not math.isnan(s)]
    check(bool(slopes), 'ramp: no slope values published', failures)
    if slopes:
        # The window covers flat floor AND a 15 deg ramp, so only the maximum
        # is diagnostic here.
        check(max(slopes) > 10.0,
              f'ramp: expected a slope above 10 deg somewhere, max was {max(slopes):.2f}',
              failures)
    c = res.counts()
    check(c.get(CAUTION, 0) + c.get(BLOCKED, 0) > 0,
          'ramp: expected the ramp to raise CAUTION or BLOCKED cells', failures)
    return res


def case_step_up(collector, failures):
    res = run_case(collector, ['scene:=step_up'], 9.0)
    assert_has_blocked(res, failures, 'step_up')
    return res


def case_drop_off(collector, failures):
    """A measured drop must keep its lower floor AND an occluded edge band.

    Deliberately NOT asserting BLOCKED cells here. The vertical face of a
    descending step is not visible from a camera standing above and behind it:
    the ray that grazes the edge only meets the lower floor further out, so the
    ground truth is an UNKNOWN shadow band between the upper and lower floor.
    Demanding a BLOCKED step at the edge would be demanding a hazard the sensor
    physically cannot measure.
    """
    res = run_case(collector, ['scene:=drop_off'], 9.0)
    assert_descends(res, failures, 'drop_off')

    heights = [h for h in res.cloud_fields('z') if not math.isnan(h)]
    check(bool([h for h in heights if abs(h) < 0.02]),
          'drop_off: the upper floor should still be observed', failures)

    c = res.counts()
    # The shadow behind the edge spans roughly 0.22 m in x across the mapped
    # width, so a handful of UNKNOWN cells is the physically expected result.
    check(c.get(UNKNOWN, 0) >= 10,
          f'drop_off: expected an UNKNOWN band behind the edge, '
          f'got {c.get(UNKNOWN, 0)} UNKNOWN cells', failures)
    check(c.get(CLEAR, 0) > 0,
          'drop_off: the floor on either side should still be usable', failures)
    return res


def case_post(collector, failures):
    res = run_case(collector, ['scene:=post'], 9.0)
    assert_has_blocked(res, failures, 'post', minimum=1)
    return res


def case_occlusion(collector, failures):
    res = run_case(collector, ['scene:=occluded'], 9.0)
    assert_has_blocked(res, failures, 'occluded')
    assert_no_free_space_invention(res, failures, 'occluded')
    return res


def case_depth_holes(collector, failures):
    """Random invalid depth must reduce coverage, not fabricate a cliff."""
    res = run_case(collector, ['scene:=flat', 'hole_fraction:=0.5'], 9.0)
    c = res.counts()
    check(c.get(BLOCKED, 0) == 0,
          f'depth_holes: dropouts must not create BLOCKED cells, got {c.get(BLOCKED, 0)}',
          failures)
    heights = [h for h in res.cloud_fields('z') if not math.isnan(h)]
    if heights:
        check(min(heights) > -0.05,
              f'depth_holes: a dropout was turned into a hole at '
              f'{min(heights):.4f} m', failures)
    return res


def case_noise(collector, failures):
    res = run_case(collector, ['scene:=flat', 'depth_noise_std_m:=0.005'], 9.0)
    c = res.counts()
    check(c.get(CLEAR, 0) > 0,
          'noise: a flat floor with 5 mm noise should still yield CLEAR cells', failures)
    return res


def case_no_tf(collector, failures):
    """Without the mount TF the mapper must drop frames, not assume identity."""
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    terrain_share = subprocess.run(
        ['ros2', 'pkg', 'prefix', 'capstone_terrain'],
        capture_output=True, text=True, env=env).stdout.strip()
    algo = os.path.join(terrain_share, 'share', 'capstone_terrain',
                        'config', 'terrain_algorithm.yaml')
    device = os.path.join(terrain_share, 'share', 'capstone_terrain',
                          'config', 'device_synthetic.yaml')

    procs = [
        subprocess.Popen(
            ['ros2', 'run', 'capstone_terrain', 'terrain_mapper',
             '--ros-args', '--params-file', algo, '--params-file', device],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, start_new_session=True),
    ]
    collector.reset()
    deadline = time.time() + 6.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
    for p in procs:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
            p.wait(timeout=10)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass

    res = Result(list(collector.grids), list(collector.diags), list(collector.clouds), '')
    check(bool(res.grids),
          'no_tf: the mapper must keep publishing a grid even with no input', failures)
    c = res.counts()
    if res.last_grid is not None:
        check(c.get(UNKNOWN, 0) == len(res.last_grid.data),
              'no_tf: with no usable input every cell must be UNKNOWN, '
              f'got {c}', failures)
    d = res.diag_values()
    check(d.get('input_stale') == 'true' or d.get('last_status') != 'OK',
          f"no_tf: expected a non-OK status, got {d.get('last_status')!r}", failures)
    check(d.get('mount_calibration') == 'UNCALIBRATED',
          'no_tf: an uncalibrated mount must be reported as UNCALIBRATED', failures)
    return res


def case_expiry(collector, failures):
    """When the input dies the map must age back to UNKNOWN, not stay 'safe'."""
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    proc = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_demo.launch.py',
         'scene:=flat', 'frames:=25'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    collector.reset()
    deadline = time.time() + 8.0
    saw_clear = False
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
        if collector.grids and CLEAR in collector.grids[-1].data:
            saw_clear = True

    # The publisher has stopped after `frames`; wait past the 3 s TTL.
    late_deadline = time.time() + 8.0
    while time.time() < late_deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)

    res = Result(list(collector.grids), list(collector.diags), list(collector.clouds), '')
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=10)
    except Exception:  # noqa: BLE001
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:  # noqa: BLE001
            pass

    check(saw_clear, 'expiry: never saw CLEAR cells while the input was alive', failures)
    c = res.counts()
    if res.last_grid is not None:
        check(c.get(CLEAR, 0) == 0,
              f'expiry: CLEAR cells survived past the TTL ({c.get(CLEAR, 0)} left)',
              failures)
        check(c.get(UNKNOWN, 0) == len(res.last_grid.data),
              f'expiry: expected an entirely UNKNOWN map after the TTL, got {c}',
              failures)
    d = res.diag_values()
    check(d.get('input_stale') == 'true',
          'expiry: diagnostics must report input_stale=true', failures)
    return res


def case_pointcloud_flat(collector, failures):
    """Exercise input_mode=pointcloud, which shares no code with the depth path."""
    res = run_case(
        collector,
        ['scene:=flat', 'input_mode:=pointcloud', 'publish_pointcloud:=true'], 9.0)
    assert_flat(res, failures, 'pointcloud_flat')
    assert_status(res, failures, 'pointcloud_flat', 'OK')
    d = res.diag_values()
    check(d.get('input_mode') == 'pointcloud',
          f"pointcloud_flat: mapper ran in {d.get('input_mode')!r} mode", failures)
    # The cloud path must not require CameraInfo at all.
    check(d.get('camera_info_source') == 'NONE',
          'pointcloud_flat: the cloud path should not consume CameraInfo, '
          f"got {d.get('camera_info_source')!r}", failures)
    check(float(d.get('frames_dropped', '1')) == 0.0,
          f"pointcloud_flat: dropped {d.get('frames_dropped')} frames", failures)
    return res


def case_pointcloud_step_up(collector, failures):
    res = run_case(
        collector,
        ['scene:=step_up', 'input_mode:=pointcloud', 'publish_pointcloud:=true'], 9.0)
    assert_has_blocked(res, failures, 'pointcloud_step_up')
    return res


def case_depth_pointcloud_agreement(collector, failures, cached):
    """Both input paths see the same scene, so the maps must agree."""
    a, b = cached.get('flat_float32'), cached.get('pointcloud_flat')
    if not a or not b or a.last_grid is None or b.last_grid is None:
        failures.append('depth_pointcloud_agreement: missing one of the two flat runs')
        return
    ha = [h for h in a.cloud_fields('z') if not math.isnan(h)]
    hb = [h for h in b.cloud_fields('z') if not math.isnan(h)]
    check(bool(ha) and bool(hb),
          'depth_pointcloud_agreement: one run produced no heights', failures)
    if ha and hb:
        # Same floor, two code paths. The paths subsample differently (depth
        # strides in u and v, the cloud strides over the point index), so cell
        # counts differ; the reconstructed floor height must not.
        check(abs(sum(ha) / len(ha) - sum(hb) / len(hb)) < 0.005,
              'depth_pointcloud_agreement: mean floor height differs by more '
              f'than 5 mm ({sum(ha)/len(ha):.5f} vs {sum(hb)/len(hb):.5f})',
              failures)
    ca, cb = a.counts(), b.counts()
    check(cb.get(BLOCKED, 0) == 0 and ca.get(BLOCKED, 0) == 0,
          'depth_pointcloud_agreement: flat floor produced BLOCKED cells', failures)


def case_bag_replay(collector, failures):
    """Record the synthetic scene to a bag, then replay it through the pipeline.

    This is the `bag_replay` run mode: a separate clock source, use_sim_time on
    the mapper, and TF coming from the bag rather than from a live publisher.
    """
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    if not wait_for_no_clock_publisher(collector):
        failures.append('bag_replay: something else is still publishing /clock')
    bag_dir = tempfile.mkdtemp(prefix='capstone_bag_')
    bag_path = os.path.join(bag_dir, 'scene')

    # --- record ---
    source = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_demo.launch.py',
         'scene:=step_up'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(5.0)
    rec = subprocess.Popen(
        ['ros2', 'bag', 'record', '-o', bag_path,
         '/camera/depth/image_raw', '/camera/depth/camera_info', '/tf', '/tf_static'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(6.0)
    for proc in (rec, source):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=15)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass
    time.sleep(2.0)

    if not os.path.isdir(bag_path):
        failures.append(f'bag_replay: no bag was written at {bag_path}')
        shutil.rmtree(bag_dir, ignore_errors=True)
        return None

    # --- replay ---
    mapper = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'bag_replay.launch.py',
         f'device_config:={_device_config(env)}'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(3.0)
    play = subprocess.Popen(
        ['ros2', 'bag', 'play', bag_path, '--clock'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    collector.reset()
    deadline = time.time() + 12.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)

    res = Result(list(collector.grids), list(collector.diags), list(collector.clouds), '')
    for proc in (play, mapper):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=15)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass
    shutil.rmtree(bag_dir, ignore_errors=True)

    check(bool(res.grids), 'bag_replay: the mapper published no grid', failures)
    d = res.diag_values()
    integrated = float(d.get('frames_integrated', '0'))
    check(integrated > 0,
          f'bag_replay: no frame was integrated from the bag (diag={d})', failures)
    check(float(d.get('tf_failures', '0')) == 0.0 or integrated > 0,
          'bag_replay: every frame failed its TF lookup', failures)
    c = res.counts()
    check(c.get(CLEAR, 0) + c.get(CAUTION, 0) + c.get(BLOCKED, 0) > 0,
          f'bag_replay: the replayed map stayed entirely UNKNOWN ({c})', failures)
    return res


def _device_config(env):
    prefix = subprocess.run(
        ['ros2', 'pkg', 'prefix', 'capstone_terrain'],
        capture_output=True, text=True, env=env).stdout.strip()
    return os.path.join(prefix, 'share', 'capstone_terrain',
                        'config', 'device_synthetic.yaml')


def case_live_topics(collector, failures):
    """The live_topics run mode: sensors already running, we only subscribe.

    The scene publisher and the mount TF are started SEPARATELY here, standing
    in for a camera driver that is already up, and live_topics.launch.py is
    given nothing but a device config.
    """
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    device = _device_config(env)

    sensors = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_demo.launch.py',
         'scene:=step_up'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(6.0)

    mapper = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'live_topics.launch.py',
         f'device_config:={device}'],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        start_new_session=True)

    collector.reset()
    deadline = time.time() + 10.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)

    res = Result(list(collector.grids), list(collector.diags), list(collector.clouds), '')
    for proc in (mapper, sensors):
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=15)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass

    check(bool(res.grids), 'live_topics: no grid published', failures)
    d = res.diag_values()
    check(d.get('last_status') == 'OK',
          f"live_topics: last_status={d.get('last_status')!r}", failures)
    check(float(d.get('frames_integrated', '0')) > 0,
          'live_topics: nothing was integrated from the running topics', failures)
    assert_has_blocked(res, failures, 'live_topics')
    return res


def case_bag_loop_reset(collector, failures):
    """A looping bag makes time jump backwards; the map must reset, not blend.

    Without the reset, the second pass would be fused on top of the first while
    the TF buffer has already rewound, producing a map that no observation
    supports.
    """
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    if not wait_for_no_clock_publisher(collector):
        failures.append('bag_loop_reset: something else is still publishing /clock')
    bag_dir = tempfile.mkdtemp(prefix='capstone_loop_')
    bag_path = os.path.join(bag_dir, 'scene')

    source = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_demo.launch.py',
         'scene:=flat'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(5.0)
    rec = subprocess.Popen(
        ['ros2', 'bag', 'record', '-o', bag_path,
         '/camera/depth/image_raw', '/camera/depth/camera_info', '/tf', '/tf_static'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(4.0)
    for proc in (rec, source):
        _stop(proc)
    time.sleep(2.0)

    if not os.path.isdir(bag_path):
        failures.append('bag_loop_reset: no bag was written')
        shutil.rmtree(bag_dir, ignore_errors=True)
        return None

    log_path = os.path.join(bag_dir, 'mapper.log')
    log_file = open(log_path, 'w')
    mapper = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'bag_replay.launch.py',
         f'device_config:={_device_config(env)}'],
        env=env, stdout=log_file, stderr=subprocess.STDOUT,
        start_new_session=True)
    time.sleep(3.0)
    play = subprocess.Popen(
        ['ros2', 'bag', 'play', bag_path, '--clock', '--loop'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    # Wait for the loop to actually happen rather than for a fixed time: a
    # slow start used to leave the first rewind outside the collection window,
    # which made this case flaky under load.
    collector.reset()
    deadline = time.time() + 45.0
    seen_reset = False
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
        if collector.diags:
            values = {kv.key: kv.value
                      for kv in collector.diags[-1].status[0].values}
            try:
                if float(values.get('time_resets', '0')) > 0:
                    seen_reset = True
            except ValueError:
                pass
        if seen_reset and len(collector.grids) > 5:
            # Give it a moment more so the final diagnostic is representative.
            settle = time.time() + 2.0
            while time.time() < settle:
                rclpy.spin_once(collector, timeout_sec=0.1)
            break

    res = Result(list(collector.grids), list(collector.diags), list(collector.clouds), '')
    for proc in (play, mapper):
        _stop(proc)
    log_file.close()
    try:
        with open(log_path) as handle:
            mapper_log = handle.read()
    except OSError:
        mapper_log = ''
    shutil.rmtree(bag_dir, ignore_errors=True)

    d = res.diag_values()
    tail = '\n         '.join(mapper_log.strip().splitlines()[-6:])
    check(float(d.get('frames_integrated', '0')) > 0,
          f'bag_loop_reset: nothing was integrated. mapper log tail:\n         {tail}',
          failures)
    interesting = {k: d.get(k) for k in (
        'time_resets', 'frames_received', 'frames_integrated', 'frames_dropped',
        'tf_failures', 'last_status', 'last_measurement_stamp_sec',
        'time_jump_tolerance_sec')}
    # Two independent witnesses to the same behaviour: the diagnostics counter
    # and the node's own log line. Under a loaded machine the collector can
    # miss the last diagnostic before shutdown, so the log is checked too --
    # it is the node saying it did the thing, not a proxy for it.
    logged_reset = 'time went backwards' in mapper_log
    counted_reset = float(d.get('time_resets', '0')) > 0
    check(logged_reset or counted_reset,
          'bag_loop_reset: the loop rewound the clock but the map was never '
          f'reset. diagnostics={interesting}\n         mapper log tail:\n'
          f'         {tail}', failures)
    c = res.counts()
    check(c.get(BLOCKED, 0) == 0,
          f'bag_loop_reset: replaying a flat floor twice invented '
          f'{c.get(BLOCKED, 0)} BLOCKED cells', failures)
    return res


def case_person_module_isolation(collector, failures):
    """The floor pipeline must run untouched with the person module present."""
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID

    terrain = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_demo.launch.py',
         'scene:=step_up'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    # No camera, no weights: the person node must come up and stay up anyway.
    person = subprocess.Popen(
        ['ros2', 'launch', 'capstone_people', 'person_detection.launch.py'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    collector.reset()
    deadline = time.time() + 10.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)

    try:
        topics = subprocess.run(['ros2', 'topic', 'list'], capture_output=True,
                                text=True, env=env, timeout=20).stdout
        nodes = subprocess.run(['ros2', 'node', 'list'], capture_output=True,
                               text=True, env=env, timeout=20).stdout
    except subprocess.TimeoutExpired:
        topics, nodes = '', ''

    res = Result(list(collector.grids), list(collector.diags), list(collector.clouds), '')
    for proc in (person, terrain):
        _stop(proc)

    check('/person_detector' in nodes,
          f'person_module_isolation: the person node did not come up: {nodes!r}',
          failures)
    d = res.diag_values()
    check(d.get('last_status') == 'OK',
          f"person_module_isolation: terrain last_status={d.get('last_status')!r} "
          'with the person module running', failures)
    assert_has_blocked(res, failures, 'person_module_isolation')
    # Detection is disabled by default, so nothing must be advertised as a
    # detection result, and above all no motion command.
    check('/cmd_vel' not in topics,
          'person_module_isolation: /cmd_vel appeared in the graph', failures)
    return res


def case_person_interface(collector, failures):
    """Validate the person module's PLUMBING, not its detection ability.

    A synthetic colour pattern is fed in with the detector enabled and the null
    backend selected. What is asserted here is that an image in produces a
    correctly-stamped, EMPTY Detection2DArray out, and that the module keeps
    reporting itself as unvalidated. This can never show that a detector
    detects people; no inference runs at all.
    """
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID

    images = subprocess.Popen(
        ['ros2', 'run', 'capstone_people', 'synthetic_image_publisher'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    detector = subprocess.Popen(
        ['ros2', 'launch', 'capstone_people', 'person_detection.launch.py',
         'enable_person_detection:=true'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    collector.reset()
    deadline = time.time() + 12.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)

    res = Result(list(collector.grids), list(collector.diags), list(collector.clouds),
                 '', list(collector.detections), list(collector.person_diags),
                 list(collector.person_images))
    for proc in (detector, images):
        _stop(proc)

    check(bool(res.person_images),
          'person_interface: the synthetic image publisher produced nothing',
          failures)
    check(bool(res.detections),
          'person_interface: no Detection2DArray was published for the incoming '
          'frames', failures)

    # Empty means "no inference ran", and it must still be published per frame.
    non_empty = [d for d in res.detections if d.detections]
    check(not non_empty,
          f'person_interface: the null backend reported {len(non_empty)} frames '
          'with detections; it must never invent one', failures)

    # Detections must carry the INPUT image header, never a fresh timestamp.
    image_stamps = {(m.header.stamp.sec, m.header.stamp.nanosec)
                    for m in res.person_images}
    image_frames = {m.header.frame_id for m in res.person_images}
    unmatched = [d for d in res.detections
                 if (d.header.stamp.sec, d.header.stamp.nanosec) not in image_stamps]
    check(len(unmatched) <= 1,
          f'person_interface: {len(unmatched)} detection messages were not stamped '
          'with an input image stamp (a re-stamped or latched result)', failures)
    bad_frame = [d for d in res.detections if d.header.frame_id not in image_frames]
    check(not bad_frame,
          'person_interface: detection frame_id did not match the input image',
          failures)

    d = res.person_diag_values()
    check(d.get('detector_validated', 'true').lower() == 'false',
          f"person_interface: detector_validated={d.get('detector_validated')!r}; "
          'a synthetic pattern must never mark the detector validated', failures)
    check(any('DETECTOR_NOT_VALIDATED' in str(v) for v in d.values())
          or 'DETECTOR_NOT_VALIDATED' in str(
              res.person_diags[-1].status[0].message if res.person_diags else ''),
          f'person_interface: DETECTOR_NOT_VALIDATED was not reported (diag={d})',
          failures)
    check(res.person_diag_level() != 0,
          'person_interface: diagnostics reported OK while the detector is '
          'unvalidated', failures)
    return res


def _observed_cells(res):
    """Number of cells the map actually has a height for."""
    return len([h for h in res.cloud_fields('z') if not math.isnan(h)])


def case_dual_camera_fusion(collector, failures):
    """Two cameras must cover more floor than the floor camera alone.

    The floor camera looks 30 deg down from 0.20 m and covers the near band;
    the person camera looks straight ahead from 0.30 m and reaches further out.
    Fusing them in one gravity-aligned map is the whole point of the two-camera
    layout, so the fused map must be strictly larger than either input alone.
    """
    dual = run_case(
        collector, ['scene:=flat', 'enable_person_camera:=true'], 11.0,
        launch_file='synthetic_dual_demo.launch.py')
    dual_cells = _observed_cells(dual)
    d = dual.diag_values()
    check(d.get('camera_names') == 'floor,person',
          f"dual_camera_fusion: camera_names={d.get('camera_names')!r}", failures)
    check(d.get('last_status') == 'OK',
          f"dual_camera_fusion: last_status={d.get('last_status')!r}", failures)
    check(float(d.get('tf_failures', '1')) == 0.0,
          f"dual_camera_fusion: {d.get('tf_failures')} TF failures", failures)
    # Multi-camera runs must stop clearing the map per frame, or each camera
    # would erase the other's contribution.
    check(d.get('single_frame_clear') == 'false',
          'dual_camera_fusion: per-frame clearing must be disabled with two '
          f"cameras, got single_frame_clear={d.get('single_frame_clear')!r}", failures)

    single = run_case(
        collector, ['scene:=flat', 'enable_person_camera:=false'], 11.0,
        launch_file='synthetic_dual_demo.launch.py')
    single_cells = _observed_cells(single)
    ds = single.diag_values()
    # A camera that is configured but disabled must not count towards the
    # multi-camera behaviour: with one active camera and accumulate:=false the
    # node has to go back to single-frame clearing.
    check(ds.get('cameras_active') == '1',
          f"dual_camera_fusion: cameras_active={ds.get('cameras_active')!r} "
          'after disabling the person camera', failures)
    check(ds.get('single_frame_clear') == 'true',
          'dual_camera_fusion: with only one active camera and '
          'accumulate:=false, per-frame clearing must come back '
          f"(single_frame_clear={ds.get('single_frame_clear')!r})", failures)

    check(dual_cells > single_cells,
          f'dual_camera_fusion: fused map covered {dual_cells} cells vs '
          f'{single_cells} for the floor camera alone; fusion added nothing',
          failures)
    check(single_cells > 0,
          'dual_camera_fusion: the floor camera alone observed nothing', failures)
    return dual


def case_dual_camera_extrinsic_error(collector, failures):
    """A wrong mount MEASUREMENT must show up as a fake step in the overlap.

    The scene generator renders the person camera from its true pose but stamps
    its frames with a deliberately offset frame, so the mapper places those
    points 6 cm too high. On a perfectly flat floor that mismatch is the only
    thing that can create a height discontinuity, which is exactly the signal a
    two-camera extrinsic check relies on.

    This is a demonstration that the error is DETECTABLE. It is not a
    calibration routine and it does not estimate the offset.
    """
    good = run_case(
        collector, ['scene:=flat', 'person_z_error_m:=0.0'], 11.0,
        launch_file='synthetic_dual_demo.launch.py')
    good_counts = good.counts()
    good_steps = [x for x in good.cloud_fields('step_m') if not math.isnan(x)]

    bad = run_case(
        collector, ['scene:=flat', 'person_z_error_m:=0.06'], 11.0,
        launch_file='synthetic_dual_demo.launch.py')
    bad_counts = bad.counts()
    bad_steps = [x for x in bad.cloud_fields('step_m') if not math.isnan(x)]

    check(good_counts.get(BLOCKED, 0) == 0,
          f'dual_camera_extrinsic_error: a correctly aligned pair on a flat '
          f'floor produced {good_counts.get(BLOCKED, 0)} BLOCKED cells', failures)
    check(bad_counts.get(BLOCKED, 0) + bad_counts.get(CAUTION, 0) > 0,
          'dual_camera_extrinsic_error: a 6 cm mount error produced no CAUTION '
          f'or BLOCKED cells ({bad_counts}); the overlap check cannot see it',
          failures)
    if good_steps and bad_steps:
        check(max(bad_steps) > max(good_steps) + 0.02,
              f'dual_camera_extrinsic_error: max step only went from '
              f'{max(good_steps):.4f} m to {max(bad_steps):.4f} m; a 6 cm '
              'extrinsic error should be clearly visible', failures)
    return bad


def case_person_range_interface(collector, failures):
    """Exercise the RGB-D range path end to end, with no detector.

    The person camera's depth stream and CameraInfo come from the two-camera
    synthetic demo; a synthetic colour pattern drives the detector. The null
    backend produces no detections, so what is validated here is the INGESTION
    and the contract: depth arrives, is converted from its encoding exactly
    once, intrinsics are cached, and an empty Detection3DArray is published per
    frame with the input header.

    It does NOT validate any distance. No person is present and no inference
    runs; range stays unvalidated.
    """
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID

    # Provides /person_camera/depth/image_raw + camera_info + the TF chain.
    scene = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_dual_demo.launch.py',
         'scene:=flat'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    images = subprocess.Popen(
        ['ros2', 'run', 'capstone_people', 'synthetic_image_publisher'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    detector = subprocess.Popen(
        ['ros2', 'launch', 'capstone_people', 'person_detection.launch.py',
         'enable_person_detection:=true', 'enable_person_range:=true'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    collector.reset()
    deadline = time.time() + 14.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)

    res = Result(
        list(collector.grids), list(collector.diags), list(collector.clouds), '',
        list(collector.detections), list(collector.person_diags),
        list(collector.person_images), list(collector.detections_3d))
    for proc in (detector, images, scene):
        _stop(proc)

    check(bool(res.detections_3d),
          'person_range_interface: no Detection3DArray was published', failures)
    non_empty = [d for d in res.detections_3d if d.detections]
    check(not non_empty,
          f'person_range_interface: {len(non_empty)} frames carried a 3D '
          'position while the null backend detected nothing', failures)

    image_stamps = {(m.header.stamp.sec, m.header.stamp.nanosec)
                    for m in res.person_images}
    unmatched = [d for d in res.detections_3d
                 if (d.header.stamp.sec, d.header.stamp.nanosec) not in image_stamps]
    check(len(unmatched) <= 1,
          f'person_range_interface: {len(unmatched)} 3D messages were not '
          'stamped with an input image stamp', failures)

    d = res.person_diag_values()
    check(d.get('range_enabled', 'False') == 'True',
          f"person_range_interface: range_enabled={d.get('range_enabled')!r}",
          failures)
    # depth_stale False is the real assertion: it proves the depth stream was
    # received, its encoding was accepted and it was converted to metres.
    check(d.get('depth_stale') == 'False',
          'person_range_interface: the depth stream never arrived or was '
          f"rejected (depth_stale={d.get('depth_stale')!r}, "
          f"last_range_status={d.get('last_range_status')!r})", failures)
    check(d.get('depth_frame_id', '') != '',
          'person_range_interface: no depth frame_id was recorded', failures)
    check(d.get('last_range_status') == 'NO_DETECTION',
          'person_range_interface: expected NO_DETECTION with the null '
          f"backend, got {d.get('last_range_status')!r}", failures)
    check(d.get('range_validated', 'True') == 'False',
          'person_range_interface: range must stay unvalidated when no '
          f"position was ever produced (got {d.get('range_validated')!r})",
          failures)
    check(d.get('positions_last_frame') == '0',
          f"person_range_interface: positions_last_frame="
          f"{d.get('positions_last_frame')!r}", failures)
    return res


def _run_calib_tool(env, seconds=5.0):
    """Run the calibration checker in JSON mode and parse its report."""
    proc = subprocess.run(
        ['ros2', 'run', 'capstone_bringup', 'dual_camera_calib_check.py',
         '--seconds', str(seconds), '--json'],
        capture_output=True, text=True, env=env, timeout=240)
    out = proc.stdout
    start = out.find('{')
    end = out.rfind('}')
    if start < 0 or end < 0:
        return None, out
    try:
        return json.loads(out[start:end + 1]), out
    except json.JSONDecodeError as exc:
        return None, f'{exc}\n{out}'


def _by_name(report, name):
    for cam in report.get('cameras', []):
        if cam['name'] == name:
            return cam
    return None


def case_dual_camera_calib_tool(collector, failures):
    """The calibration checker must recover a KNOWN injected mount error.

    A flat floor is the calibration target: every camera should reconstruct it
    as z = 0 with an upward normal. The synthetic rig lets a specific error be
    injected into the BELIEVED mount while the camera physically stays put, so
    the tool's output can be checked against ground truth instead of being
    taken on faith. This also locks the sign convention of the corrections it
    prints, which is the part that is easy to get backwards.
    """
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID

    # ---- 1. no error: both cameras must agree with the floor ----
    scene = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_dual_demo.launch.py',
         'scene:=flat'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(9.0)
    clean, raw = _run_calib_tool(env)
    _stop(scene)

    if clean is None:
        failures.append(f'dual_camera_calib_tool: no JSON from the tool: {raw[:400]}')
        return None
    check(not clean['problems'],
          f"dual_camera_calib_tool: tool reported problems {clean['problems']}",
          failures)
    for name in ('floor', 'person'):
        cam = _by_name(clean, name)
        if cam is None:
            failures.append(f'dual_camera_calib_tool: no result for {name!r}')
            continue
        check(abs(cam['z_at_ref']) < 0.005,
              f"dual_camera_calib_tool: {name} floor height {cam['z_at_ref']:+.4f} m "
              'with no injected error', failures)
        check(abs(cam['pitch_deg']) < 0.2,
              f"dual_camera_calib_tool: {name} pitch {cam['pitch_deg']:+.3f} deg "
              'with no injected error', failures)
        check(cam['height_ok'] and cam['tilt_ok'],
              f'dual_camera_calib_tool: {name} not reported as OK when aligned',
              failures)

    # ---- 2. a known 5 cm height error on the person camera ----
    wait_for_clean_graph(collector)
    scene = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_dual_demo.launch.py',
         'scene:=flat', 'person_z_error_m:=0.05'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(9.0)
    zrep, raw = _run_calib_tool(env)
    _stop(scene)

    if zrep is None:
        failures.append(f'dual_camera_calib_tool: no JSON (z case): {raw[:400]}')
    else:
        person = _by_name(zrep, 'person')
        floor = _by_name(zrep, 'floor')
        if person and floor:
            check(abs(person['z_at_ref'] - 0.05) < 0.005,
                  'dual_camera_calib_tool: a 0.050 m injected error was measured '
                  f"as {person['z_at_ref']:+.4f} m", failures)
            check(abs(floor['z_at_ref']) < 0.005,
                  'dual_camera_calib_tool: the untouched floor camera moved to '
                  f"{floor['z_at_ref']:+.4f} m", failures)
            # The correction must point back at the truth, 0.30 m.
            check(abs(person['corrected_body_z_m'] - 0.30) < 0.005,
                  'dual_camera_calib_tool: corrected body z is '
                  f"{person['corrected_body_z_m']:+.4f} m, expected +0.3000", failures)
            check(not person['height_ok'],
                  'dual_camera_calib_tool: a 5 cm error was reported as OK', failures)
        pairs = zrep.get('pairs', []) if zrep else []
        check(bool(pairs) and abs(pairs[0]['delta_z_m'] - 0.05) < 0.005,
              f'dual_camera_calib_tool: pair height disagreement {pairs}', failures)

    # ---- 3. a known 2 deg mount-angle error ----
    wait_for_clean_graph(collector)
    scene = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_dual_demo.launch.py',
         'scene:=flat', 'person_pitch_error_deg:=2.0'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(9.0)
    prep, raw = _run_calib_tool(env)
    _stop(scene)

    if prep is None:
        failures.append(f'dual_camera_calib_tool: no JSON (pitch case): {raw[:400]}')
    else:
        person = _by_name(prep, 'person')
        if person:
            # Sign convention: a believed down-angle 2 deg too large shows up as
            # a fitted pitch of -2 deg. Getting this backwards would send the
            # operator the wrong way on every calibration attempt.
            check(abs(person['pitch_deg'] + 2.0) < 0.2,
                  'dual_camera_calib_tool: a +2.0 deg mount error must appear as '
                  f"pitch -2.0 deg, got {person['pitch_deg']:+.3f}", failures)
            check(abs(person['corrected_down_angle_deg']) < 0.2,
                  'dual_camera_calib_tool: corrected down-angle should return to '
                  f"0.0 deg, got {person['corrected_down_angle_deg']:+.3f}", failures)
            check(not person['tilt_ok'],
                  'dual_camera_calib_tool: a 2 deg tilt was reported as OK', failures)
    return None


def case_dual_camera_no_false_time_reset(collector, failures):
    """Two unsynchronised cameras must not look like a clock reset.

    Regression test for a real bug: time reversal was judged against a single
    shared "last stamp", so the normal interleaving of two independent camera
    streams (1-32 ms apart, measured) was read as time going backwards and
    wiped the whole map several times per second. Reversal is now judged per
    camera, against a tolerance.

    A genuine backwards jump is still caught -- see bag_loop_reset.
    """
    res = run_case(
        collector, ['scene:=flat', 'enable_person_camera:=true'], 13.0,
        launch_file='synthetic_dual_demo.launch.py')
    d = res.diag_values()

    resets = float(d.get('time_resets', '-1'))
    check(resets == 0.0,
          f'dual_camera_no_false_time_reset: {resets:.0f} spurious map resets '
          'while two cameras ran normally; inter-camera stamp jitter is being '
          'mistaken for a clock reset', failures)
    check(float(d.get('frames_integrated', '0')) > 20,
          f"dual_camera_no_false_time_reset: only "
          f"{d.get('frames_integrated')} frames integrated", failures)
    check(d.get('last_status') == 'OK',
          f"dual_camera_no_false_time_reset: last_status={d.get('last_status')!r}",
          failures)
    # The tolerance must stay far below a bag-loop sized jump, or real resets
    # would be missed.
    tol = float(d.get('time_jump_tolerance_sec', '999'))
    check(0.0 < tol < 1.0,
          f'dual_camera_no_false_time_reset: implausible time jump tolerance {tol}',
          failures)
    return res


def case_accumulate_moving_flat(collector, failures):
    """Accumulate across frames while the robot moves, on a flat floor.

    This is the rolling-window path: the map lives in a gravity-aligned odom
    frame and slides with the robot, and frames from different poses are fused.
    If the slide resampled heights, or if a frame were fused with the wrong
    pose, a perfectly flat floor would come back warped. So "still flat, and
    bigger than one frame" is the assertion.

    Fake odometry is used, which is allowed ONLY in the synthetic demo.
    """
    res = run_case(
        collector,
        ['scene:=flat', 'accumulate:=true', 'motion:=forward',
         'forward_speed_mps:=0.15'],
        13.0)

    d = res.diag_values()
    check(d.get('accumulate') == 'true',
          f"accumulate_moving_flat: accumulate={d.get('accumulate')!r}", failures)
    check(d.get('robot_tf_available') == 'true',
          'accumulate_moving_flat: the robot pose was not available, so the '
          'window could not follow the robot', failures)
    check(float(d.get('tf_failures', '1')) == 0.0,
          f"accumulate_moving_flat: {d.get('tf_failures')} TF failures", failures)
    check(float(d.get('time_resets', '1')) == 0.0,
          f"accumulate_moving_flat: {d.get('time_resets')} spurious map resets",
          failures)

    c = res.counts()
    check(c.get(BLOCKED, 0) == 0,
          f'accumulate_moving_flat: accumulating a flat floor while moving '
          f'produced {c.get(BLOCKED, 0)} BLOCKED cells', failures)
    # A single stationary frame covers a few hundred cells; driving forward and
    # fusing must cover clearly more than that.
    observed = float(d.get('cells_observed', '0'))
    check(observed > 400,
          f'accumulate_moving_flat: only {observed:.0f} cells observed after '
          'driving forward; the window is probably not accumulating', failures)

    heights = [h for h in res.cloud_fields('z') if not math.isnan(h)]
    check(bool(heights), 'accumulate_moving_flat: no heights published', failures)
    if heights:
        worst = max(abs(h) for h in heights)
        check(worst < 0.02,
              f'accumulate_moving_flat: fused floor deviates by {worst:.4f} m; '
              'poses or the rolling shift are being applied wrongly', failures)
    slopes = [x for x in res.cloud_fields('slope_deg') if not math.isnan(x)]
    if slopes:
        check(max(slopes) < 3.0,
              f'accumulate_moving_flat: max slope {max(slopes):.3f} deg on a '
              'flat floor', failures)

    # The window must actually have travelled with the robot.
    origins = res.grid_origins()
    if len(origins) >= 2:
        moved = max(abs(origins[-1][0] - origins[0][0]),
                    abs(origins[-1][1] - origins[0][1]))
        check(moved > 0.10,
              f'accumulate_moving_flat: the map origin moved only {moved:.3f} m '
              'while the robot drove; the window is not rolling', failures)
    return res


def case_accumulate_moving_step(collector, failures):
    """A curb must stay sharp when fused from several poses, not smear away.

    The speed is deliberately low. Driving fast past the step is not a failure
    of the mapper: once the robot has passed it, the step leaves the observed
    band and the cells behind expire on the TTL, exactly as designed. So the
    step is kept inside the observed band for the whole run, and the assertion
    is on the WORST grid seen during the run rather than only the last one.
    """
    res = run_case(
        collector,
        ['scene:=step_up', 'accumulate:=true', 'motion:=forward',
         'forward_speed_mps:=0.02'],
        13.0)
    d = res.diag_values()
    check(float(d.get('tf_failures', '1')) == 0.0,
          f"accumulate_moving_step: {d.get('tf_failures')} TF failures", failures)
    check(float(d.get('time_resets', '1')) == 0.0,
          f"accumulate_moving_step: {d.get('time_resets')} spurious map resets",
          failures)

    blocked_peak = res.max_count_over_time(BLOCKED)
    check(blocked_peak >= 3,
          f'accumulate_moving_step: the 6 cm curb never produced BLOCKED cells '
          f'while fusing across poses (peak {blocked_peak})', failures)

    # While the step is in view, both surfaces must be present at once: the
    # lower floor near 0 and the 6 cm top. Fusing frames from different poses
    # must not average them together.
    heights = sorted(h for h in res.cloud_fields('z') if not math.isnan(h))
    check(bool(heights), 'accumulate_moving_step: no heights', failures)
    if heights:
        low = [h for h in heights if h < 0.02]
        high = [h for h in heights if h > 0.04]
        check(bool(low) and bool(high),
              'accumulate_moving_step: fusing across poses lost one of the two '
              f'surfaces (min {heights[0]:.4f}, max {heights[-1]:.4f})', failures)
        check(heights[-1] < 0.10,
              f'accumulate_moving_step: top surface drifted to {heights[-1]:.4f} m, '
              'expected about 0.06', failures)
    return res


def case_dual_camera_one_dies(collector, failures):
    """One camera dying must not take the other, or the map, with it.

    On a two-camera robot a USB dropout or a driver crash is an ordinary event.
    The surviving camera has to keep feeding the map, and the diagnostics have
    to say WHICH camera is dead -- that is the whole reason each camera gets
    its own DiagnosticStatus instead of one merged summary.
    """
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID

    proc = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_dual_demo.launch.py',
         'scene:=step_up'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    collector.reset()
    deadline = time.time() + 11.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
    before = Result(list(collector.grids), list(collector.diags),
                    list(collector.clouds), '')
    cams_before = _per_camera_status(before)
    check(set(cams_before) == {'floor', 'person'},
          f'dual_camera_one_dies: expected both cameras, got {list(cams_before)}',
          failures)
    for name, st in cams_before.items():
        check(st['values'].get('last_status') == 'OK',
              f"dual_camera_one_dies: {name} was not OK before the kill "
              f"({st['values'].get('last_status')!r})", failures)

    # Kill ONLY the person camera's source.
    killed = subprocess.run(
        ['pgrep', '-f', 'person_scene_publisher'],
        capture_output=True, text=True).stdout.split()
    for pid in killed:
        try:
            os.kill(int(pid), signal.SIGKILL)
        except (ProcessLookupError, ValueError):
            pass
    check(bool(killed),
          'dual_camera_one_dies: could not find the person scene publisher to kill',
          failures)

    collector.reset()
    deadline = time.time() + 12.0
    while time.time() < deadline:
        rclpy.spin_once(collector, timeout_sec=0.1)
    after = Result(list(collector.grids), list(collector.diags),
                   list(collector.clouds), '')
    _stop(proc)

    cams_after = _per_camera_status(after)
    person = cams_after.get('person')
    floor = cams_after.get('floor')

    check(person is not None and person['values'].get('input_stale') == 'true',
          'dual_camera_one_dies: the dead camera is not reported as stale '
          f"({person['values'].get('input_stale') if person else 'missing'})",
          failures)
    check(person is not None and person['level'] != 0,
          'dual_camera_one_dies: the dead camera still reports OK level', failures)
    check(floor is not None and floor['values'].get('last_status') == 'OK',
          'dual_camera_one_dies: the surviving camera stopped working '
          f"({floor['values'].get('last_status') if floor else 'missing'})",
          failures)
    check(floor is not None and floor['values'].get('input_stale') == 'false',
          'dual_camera_one_dies: the surviving camera was marked stale', failures)

    # The map must still be produced by the survivor, not collapse to UNKNOWN.
    c = after.counts()
    check(c.get(CLEAR, 0) + c.get(CAUTION, 0) + c.get(BLOCKED, 0) > 0,
          f'dual_camera_one_dies: the map went entirely UNKNOWN after one '
          f'camera died ({c})', failures)
    d = after.diag_values()
    check(d.get('input_stale') == 'false',
          'dual_camera_one_dies: the aggregate reports stale input even though '
          'one camera is still delivering', failures)
    return after


def _per_camera_status(res):
    """Map camera name -> {'level', 'values'} from the last DiagnosticArray."""
    out = {}
    if not res.diags:
        return out
    for st in res.diags[-1].status:
        if not st.name.startswith('terrain_mapper: '):
            continue
        name = st.name.split('terrain_mapper: ', 1)[1]
        out[name] = {'level': st.level,
                     'values': {kv.key: kv.value for kv in st.values}}
    return out


def case_launch_override_takes_effect(collector, failures):
    """A launch argument must actually reach the node.

    Regression test for a silent failure: ROS 2 resolves a more SPECIFIC node
    key in a parameter file over a wildcard one regardless of file order. A
    device config written as `terrain_mapper:` therefore beat the `/**`
    override that launch_ros generates, and `min_depth_m:=0.8` did nothing at
    all -- no error, no warning, just the old value still in effect.

    Asserted through the published diagnostics rather than through `ros2 param
    get`, so it checks the value the algorithm actually used.
    """
    res = run_case(
        collector, ['scene:=flat', 'min_depth_m:=0.80'], 11.0,
        launch_file='synthetic_dual_demo.launch.py')

    cams = {}
    if res.diags:
        for st in res.diags[-1].status:
            if st.name.startswith('terrain_mapper: '):
                cams[st.name.split('terrain_mapper: ', 1)[1]] = {
                    kv.key: kv.value for kv in st.values}
    check(bool(cams),
          'launch_override_takes_effect: no per-camera diagnostics', failures)
    for name, vals in cams.items():
        gate = vals.get('range_gate_m', '')
        check(gate.startswith('0.80'),
              f'launch_override_takes_effect: {name} range gate is {gate!r}; the '
              'launch argument min_depth_m:=0.80 did not reach the node',
              failures)
    return res


def case_no_motion_publisher(collector, failures):
    """Our nodes must not advertise any motion-command topic."""
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = DOMAIN_ID
    proc = subprocess.Popen(
        ['ros2', 'launch', 'capstone_bringup', 'synthetic_demo.launch.py', 'scene:=flat'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(6.0)
    try:
        topics = subprocess.run(
            ['ros2', 'topic', 'list', '-t'],
            capture_output=True, text=True, env=env, timeout=20).stdout
        info = subprocess.run(
            ['ros2', 'node', 'info', '/terrain_mapper'],
            capture_output=True, text=True, env=env, timeout=20).stdout
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=10)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass

    for banned in ('/cmd_vel', 'geometry_msgs/msg/Twist'):
        check(banned not in topics,
              f'no_motion_publisher: {banned} appeared in the ROS graph', failures)
    check('Twist' not in info,
          'no_motion_publisher: terrain_mapper exposes a Twist interface', failures)
    check('Publishers:' in info,
          'no_motion_publisher: could not read terrain_mapper node info', failures)
    return None


CASES = [
    ('flat_float32', case_flat_float32),
    ('flat_uint16', case_flat_uint16),
    ('unit_equivalence', None),          # derived from the two flat runs
    ('ramp', case_ramp),
    ('step_up', case_step_up),
    ('drop_off', case_drop_off),
    ('post', case_post),
    ('occluded', case_occlusion),
    ('depth_holes', case_depth_holes),
    ('noise', case_noise),
    ('pointcloud_flat', case_pointcloud_flat),
    ('pointcloud_step_up', case_pointcloud_step_up),
    ('depth_pointcloud_agreement', None),   # derived from the two flat runs
    ('accumulate_moving_flat', case_accumulate_moving_flat),
    ('accumulate_moving_step', case_accumulate_moving_step),
    ('bag_replay', case_bag_replay),
    ('live_topics', case_live_topics),
    ('bag_loop_reset', case_bag_loop_reset),
    ('person_module_isolation', case_person_module_isolation),
    ('person_interface', case_person_interface),
    ('person_range_interface', case_person_range_interface),
    ('dual_camera_fusion', case_dual_camera_fusion),
    ('dual_camera_extrinsic_error', case_dual_camera_extrinsic_error),
    ('dual_camera_calib_tool', case_dual_camera_calib_tool),
    ('dual_camera_no_false_time_reset', case_dual_camera_no_false_time_reset),
    ('dual_camera_one_dies', case_dual_camera_one_dies),
    ('launch_override_takes_effect', case_launch_override_takes_effect),
    ('no_tf', case_no_tf),
    ('expiry', case_expiry),
    ('no_motion_publisher', case_no_motion_publisher),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--only', action='append', default=None,
                        help='run only the named case(s)')
    parser.add_argument('--list', action='store_true')
    opts = parser.parse_args()

    if opts.list:
        for name, _ in CASES:
            print(name)
        return 0

    os.environ['ROS_DOMAIN_ID'] = DOMAIN_ID
    rclpy.init()
    collector = Collector()

    cached = {}
    all_failures = []
    summary = []
    started = time.time()

    try:
        for name, fn in CASES:
            if opts.only and name not in opts.only:
                summary.append((name, 'SKIPPED', 0.0))
                continue
            clean, leftovers = wait_for_clean_graph(collector)
            if not clean:
                print(f'    (warning) stale nodes still in the graph before '
                      f'{name}: {leftovers}', flush=True)
            t0 = time.time()
            failures = []
            if name == 'unit_equivalence':
                case_unit_equivalence(collector, failures, cached)
            elif name == 'depth_pointcloud_agreement':
                case_depth_pointcloud_agreement(collector, failures, cached)
            else:
                res = fn(collector, failures)
                if res is not None:
                    cached[name] = res
            dt = time.time() - t0
            summary.append((name, 'PASS' if not failures else 'FAIL', dt))
            all_failures.extend(failures)
            print(f'[{"PASS" if not failures else "FAIL"}] {name} ({dt:.1f}s)', flush=True)
            for f in failures:
                print(f'    {f}', flush=True)
    finally:
        collector.destroy_node()
        rclpy.shutdown()

    print('\n=== synthetic integration summary ===')
    for name, status, dt in summary:
        print(f'{status:8s} {name:22s} {dt:5.1f}s')
    print(f'total {time.time() - started:.1f}s, {len(all_failures)} failure(s)')
    return 1 if all_failures else 0


if __name__ == '__main__':
    sys.exit(main())
