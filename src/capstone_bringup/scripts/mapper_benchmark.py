#!/usr/bin/env python3
# Copyright 2026 rescue-ugv-project
# SPDX-License-Identifier: Apache-2.0
"""Measure what the terrain mapper costs ON THIS MACHINE, with no camera.

Run this on the robot. It answers the only question that matters for porting:
"at the depth resolution my camera actually produces, what update rate and CPU
does the mapper need here, and which depth_subsample should I use?"

It needs no camera, no bag and no robot motion. It synthesises a flat-floor
depth image analytically (no ray marching, so the generator costs almost
nothing and the measurement is of the MAPPER, not of the test rig), publishes
it at a fixed rate together with the TF chain, and runs the real terrain_mapper
against it.

    # single configuration
    ros2 run capstone_bringup mapper_benchmark.py --width 640 --height 400

    # find the subsample that holds 10 Hz on this machine
    ros2 run capstone_bringup mapper_benchmark.py --sweep-subsample

Nothing here publishes a motion command.
"""

import argparse
import math
import os
import platform
import signal
import statistics
import subprocess
import sys
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
import rclpy.time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

OPTICAL_FRAME = 'floor_camera_depth_optical_frame'


def host_info():
    """Describe the machine, so a saved result says where it came from."""
    info = {
        'machine': platform.machine(),
        'system': f'{platform.system()} {platform.release()}',
        'cpus': str(os.cpu_count()),
        'ros_distro': os.environ.get('ROS_DISTRO', '?'),
    }
    try:
        with open('/proc/cpuinfo') as fh:
            for line in fh:
                if line.startswith(('model name', 'Model')):
                    info['cpu_model'] = line.split(':', 1)[1].strip()
                    break
    except OSError:
        pass
    # Jetson boards identify themselves here; absent on a normal PC.
    for path in ('/etc/nv_tegra_release', '/proc/device-tree/model'):
        try:
            with open(path, 'rb') as fh:
                info['platform_id'] = fh.read().decode(errors='replace').strip('\x00\n')
            break
        except OSError:
            continue
    return info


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


def flat_floor_depth(width, height, fx, fy, cx, cy, cam_pos, cam_rot, max_range):
    """Analytic optical-axis depth of a flat floor at z = 0.

    Solved directly instead of ray-marched: the point of this tool is to load
    the mapper, not the generator.
    """
    uu, vv = np.meshgrid(np.arange(width, dtype=np.float64),
                         np.arange(height, dtype=np.float64))
    rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu)], axis=-1)
    world = rays @ cam_rot.T
    dz = world[..., 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.where(dz < -1e-9, -cam_pos[2] / dz, 0.0)
    t[~np.isfinite(t)] = 0.0
    t[t > max_range] = 0.0
    return t


class BenchPublisher(Node):
    """Publishes one pre-computed depth frame plus the TF chain, at a fixed rate."""

    def __init__(self, args):
        """Set up publishers and wait for the mount transform."""
        super().__init__('mapper_benchmark_source')
        self.args = args
        sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=5)
        self.depth_pub = self.create_publisher(
            Image, args.depth_topic, sensor_qos)
        self.info_pub = self.create_publisher(
            CameraInfo, args.camera_info_topic, 10)
        self.br = TransformBroadcaster(self)
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.frames = 0
        self.buffer_bytes = None
        self.info = None
        self.timer = None

    def send_odom(self):
        """Publish a stationary odom -> base_link, stamped now."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.rotation.w = 1.0
        self.br.sendTransform(t)

    def prepare(self, timeout=15.0):
        """Look up the mount TF and render the single frame we will republish."""
        deadline = time.time() + timeout
        mount = None
        while time.time() < deadline:
            self.send_odom()
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                mount = self.buf.lookup_transform(
                    'base_link', OPTICAL_FRAME, rclpy.time.Time())
                break
            except Exception:  # noqa: BLE001
                continue
        if mount is None:
            return False

        q = mount.transform.rotation
        rot = quat_to_matrix(q.x, q.y, q.z, q.w)
        pos = np.array([mount.transform.translation.x,
                        mount.transform.translation.y,
                        mount.transform.translation.z])

        w, h = self.args.width, self.args.height
        fx = (w / 2.0) / math.tan(math.radians(self.args.hfov_deg) / 2.0)
        depth = flat_floor_depth(w, h, fx, fx, (w - 1) / 2.0, (h - 1) / 2.0,
                                 pos, rot, self.args.max_depth)
        self.valid_px = int(np.count_nonzero(depth))
        if self.args.encoding == '16UC1':
            self.buffer_bytes = np.round(depth * 1000.0).astype(np.uint16).tobytes()
            self.step = w * 2
        else:
            self.buffer_bytes = depth.astype(np.float32).tobytes()
            self.step = w * 4

        info = CameraInfo()
        info.width, info.height = w, h
        info.header.frame_id = OPTICAL_FRAME
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [fx, 0.0, (w - 1) / 2.0, 0.0, fx, (h - 1) / 2.0, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, (w - 1) / 2.0, 0.0,
                  0.0, fx, (h - 1) / 2.0, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        self.info = info
        self.timer = self.create_timer(1.0 / self.args.rate, self.tick)
        return True

    def tick(self):
        """Publish one frame."""
        now = self.get_clock().now()
        self.send_odom()
        msg = Image()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = OPTICAL_FRAME
        msg.width, msg.height = self.args.width, self.args.height
        msg.encoding = self.args.encoding
        msg.step = self.step
        msg.data = self.buffer_bytes
        self.info.header.stamp = now.to_msg()
        self.info_pub.publish(self.info)
        self.depth_pub.publish(msg)
        self.frames += 1


class Watcher(Node):
    """Collects the mapper's grid timing and diagnostics."""

    def __init__(self):
        """Subscribe to the mapper outputs."""
        super().__init__('mapper_benchmark_watcher')
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.grid_times = []
        self.diags = []
        self.create_subscription(
            OccupancyGrid, '/terrain/traversability',
            lambda _m: self.grid_times.append(time.time()), qos)
        self.create_subscription(
            DiagnosticArray, '/terrain/diagnostics', self.diags.append, qos)

    def diag_values(self):
        """Latest aggregate diagnostic as a plain dict."""
        if not self.diags:
            return {}
        return {kv.key: kv.value for kv in self.diags[-1].status[0].values}


def resolve_worker_pid(launcher_pid, name='terrain_mapper', timeout=8.0):
    """Find the real node process behind a `ros2 run` launcher.

    `ros2 run` is a Python wrapper that spawns the executable as a child, so
    measuring the launcher reports the wrapper (near 0 % CPU, ~29 MB of Python)
    instead of the node. Walk down to the actual worker.
    """
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            out = subprocess.run(['pgrep', '-x', name],
                                 capture_output=True, text=True).stdout.split()
        except OSError:
            out = []
        for pid in out:
            try:
                with open(f'/proc/{pid}/status') as fh:
                    for line in fh:
                        if line.startswith('PPid:'):
                            if int(line.split()[1]) == launcher_pid:
                                return int(pid)
                            break
            except (OSError, ValueError):
                continue
        if len(out) == 1:
            return int(out[0])
        time.sleep(0.3)
    return None


def read_proc_stats(pid):
    """Return (cpu_jiffies, rss_kb) for a pid, or None."""
    try:
        with open(f'/proc/{pid}/stat') as fh:
            parts = fh.read().split()
        utime, stime = int(parts[13]), int(parts[14])
        with open(f'/proc/{pid}/status') as fh:
            rss = 0
            for line in fh:
                if line.startswith('VmRSS:'):
                    rss = int(line.split()[1])
                    break
        return utime + stime, rss
    except (OSError, IndexError, ValueError):
        return None


def run_once(args, subsample):
    """Run the mapper for one configuration and return the measurements."""
    env = dict(os.environ)
    share = subprocess.run(['ros2', 'pkg', 'prefix', 'capstone_terrain'],
                           capture_output=True, text=True, env=env).stdout.strip()
    algo = os.path.join(share, 'share', 'capstone_terrain', 'config',
                        'terrain_algorithm.yaml')
    device = os.path.join(share, 'share', 'capstone_terrain', 'config',
                          'device_synthetic.yaml')

    stray = _kill_stray_sources()
    if stray:
        print(f'  (경고) 이전 실행의 발행기 {stray}개를 정리했다', flush=True)

    mount = subprocess.Popen(
        ['ros2', 'run', 'capstone_terrain', 'camera_mount_tf',
         '--ros-args', '--params-file', device],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)
    time.sleep(2.0)

    source_cmd = [
        sys.executable, os.path.abspath(__file__), '--source-only',
        '--width', str(args.width), '--height', str(args.height),
        '--hfov-deg', str(args.hfov_deg), '--encoding', args.encoding,
        '--rate', str(args.rate), '--max-depth', str(args.max_depth),
        '--depth-topic', args.depth_topic,
        '--camera-info-topic', args.camera_info_topic,
    ]
    source = subprocess.Popen(
        source_cmd, env=env, stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL, start_new_session=True)
    time.sleep(3.0)
    if source.poll() is not None:
        _kill(mount)
        return None

    mapper = subprocess.Popen(
        ['ros2', 'run', 'capstone_terrain', 'terrain_mapper', '--ros-args',
         '--params-file', algo, '--params-file', device,
         '-p', f'depth_subsample:={subsample}',
         '-p', f'map.resolution:={args.map_resolution}'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        start_new_session=True)

    watcher = Watcher()
    worker_pid = resolve_worker_pid(mapper.pid)
    warm = time.time() + args.warmup
    while time.time() < warm:
        rclpy.spin_once(watcher, timeout_sec=0.05)

    watcher.grid_times.clear()
    if worker_pid is None:
        worker_pid = resolve_worker_pid(mapper.pid, timeout=2.0)
    start_stats = read_proc_stats(worker_pid) if worker_pid else None
    t0 = time.time()
    deadline = t0 + args.duration
    peak_rss = 0
    while time.time() < deadline:
        # Only listen here. The generator has its own process, so this loop
        # must not busy-spin and steal time from the node under test.
        rclpy.spin_once(watcher, timeout_sec=0.05)
        if worker_pid:
            st = read_proc_stats(worker_pid)
            if st:
                peak_rss = max(peak_rss, st[1])
    wall = time.time() - t0
    end_stats = read_proc_stats(worker_pid) if worker_pid else None

    result = {'subsample': subsample, 'worker_pid': worker_pid}
    times = watcher.grid_times
    if len(times) >= 3:
        span = times[-1] - times[0]
        result['map_hz'] = (len(times) - 1) / span if span > 0 else float('nan')
        periods = sorted(b - a for a, b in zip(times, times[1:]))
        result['period_med_ms'] = statistics.median(periods) * 1000.0
        result['period_p95_ms'] = periods[max(0, int(len(periods) * 0.95) - 1)] * 1000.0
    else:
        result['map_hz'] = float('nan')
        result['period_med_ms'] = float('nan')
        result['period_p95_ms'] = float('nan')

    if start_stats and end_stats:
        ticks = os.sysconf('SC_CLK_TCK')
        result['cpu_pct'] = 100.0 * (end_stats[0] - start_stats[0]) / ticks / wall
    else:
        result['cpu_pct'] = float('nan')
    result['rss_mb'] = peak_rss / 1024.0
    result.update({k: watcher.diag_values().get(k, '?') for k in (
        'frames_received', 'frames_integrated', 'frames_dropped',
        'tf_failures', 'points_inserted_last_frame', 'cells_observed')})

    watcher.destroy_node()
    _kill(source)
    _kill(mapper)
    _kill(mount)
    time.sleep(1.5)
    return result


def _kill(proc):
    """SIGINT a process group, escalating to SIGKILL, and confirm it died."""
    for sig in (signal.SIGINT, signal.SIGKILL):
        if proc.poll() is not None:
            return
        try:
            os.killpg(os.getpgid(proc.pid), sig)
        except (ProcessLookupError, PermissionError):
            return
        try:
            proc.wait(timeout=8)
            return
        except subprocess.TimeoutExpired:
            continue


def _kill_stray_sources():
    """Kill any source process left over from an earlier, crashed run.

    A leftover source keeps publishing to the same topic, so the node under
    test silently receives twice the intended frame rate and the measurement
    is wrong in a way that looks like a performance regression.
    """
    try:
        out = subprocess.run(['pgrep', '-f', 'mapper_benchmark.py --source-only'],
                             capture_output=True, text=True).stdout.split()
    except OSError:
        return 0
    killed = 0
    for pid in out:
        if int(pid) == os.getpid():
            continue
        try:
            os.kill(int(pid), signal.SIGKILL)
            killed += 1
        except (ProcessLookupError, ValueError, PermissionError):
            pass
    if killed:
        time.sleep(1.0)
    return killed


def main():
    """Run the benchmark and print a recommendation."""
    ap = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=400)
    ap.add_argument('--hfov-deg', type=float, default=60.0)
    ap.add_argument('--encoding', default='16UC1', choices=('16UC1', '32FC1'),
                    help='16UC1 matches the vendored Astra driver')
    ap.add_argument('--rate', type=float, default=10.0,
                    help='depth frames per second to feed the mapper')
    ap.add_argument('--target-hz', type=float, default=10.0,
                    help='map update rate the configuration must hold')
    ap.add_argument('--subsample', type=int, default=2)
    ap.add_argument('--sweep-subsample', action='store_true')
    ap.add_argument('--map-resolution', type=float, default=0.05)
    ap.add_argument('--max-depth', type=float, default=4.0)
    ap.add_argument('--duration', type=float, default=15.0)
    ap.add_argument('--warmup', type=float, default=6.0)
    ap.add_argument('--depth-topic', default='/camera/depth/image_raw')
    ap.add_argument('--camera-info-topic', default='/camera/depth/camera_info')
    # Internal: run only the depth source. The benchmark re-invokes itself with
    # this so the generator sits in its OWN process, exactly like a real driver
    # would. Running it in-process made the measurement loop and the generator
    # fight for the same interpreter and depressed the mapper's throughput.
    ap.add_argument('--source-only', action='store_true',
                    help=argparse.SUPPRESS)
    args = ap.parse_args()

    if args.source_only:
        rclpy.init()
        node = BenchPublisher(args)
        if not node.prepare():
            print('source: mount TF never arrived', file=sys.stderr)
            return 1
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        return 0

    info = host_info()
    print('=== 이 기계 ===')
    for k, v in info.items():
        print(f'  {k:12s} {v}')
    print(f"\n=== 조건 ===\n  Depth {args.width}x{args.height} {args.encoding} "
          f"@ {args.rate:.0f} Hz, 지도 해상도 {args.map_resolution} m, "
          f"목표 {args.target_hz:.0f} Hz")

    rclpy.init()
    results = []
    try:
        levels = (1, 2, 3, 4) if args.sweep_subsample else (args.subsample,)
        print(f"\n{'subsample':>10s} {'점/프레임':>10s} {'지도 Hz':>9s} "
              f"{'주기 med':>9s} {'주기 p95':>9s} {'CPU':>7s} {'RSS':>8s} "
              f"{'드롭':>6s}  판정")
        for ss in levels:
            r = run_once(args, ss)
            if r is None:
                print(f'{ss:10d}   실패: 장착 TF를 못 받았다 '
                      '(camera_mount_tf가 안 떴거나 device_synthetic.yaml 문제)')
                continue
            ok = (not math.isnan(r['map_hz'])
                  and r['map_hz'] >= args.target_hz * 0.95)
            verdict = '목표 달성' if ok else '목표 미달'
            print(f"{ss:10d} {r['points_inserted_last_frame']:>10s} "
                  f"{r['map_hz']:9.2f} {r['period_med_ms']:8.1f}ms "
                  f"{r['period_p95_ms']:8.1f}ms {r['cpu_pct']:6.1f}% "
                  f"{r['rss_mb']:7.1f}MB {r['frames_dropped']:>6s}  {verdict}")
            results.append((ss, r, ok))
    finally:
        rclpy.shutdown()

    print()
    passing = [ss for ss, _r, ok in results if ok]
    if not results:
        print('  측정된 구성이 없다.')
        return 1
    if passing:
        best = min(passing)
        print(f'  ▶ 권장: depth_subsample = {best} '
              f'(목표 {args.target_hz:.0f} Hz를 지키는 가장 조밀한 값)')
        print('    terrain_algorithm.yaml 의 depth_subsample 에 넣어라.')
    else:
        print('  ▶ 어떤 subsample 로도 목표를 못 지켰다. 선택지:')
        print('    - 카메라 해상도나 FPS 를 낮춘다')
        print('    - map.resolution 을 키운다 (관측 셀 수가 줄어 비용이 준다)')
        print('    - update_rate_hz 목표 자체를 낮춘다')
    print('\n  주의: 합성 평면 입력 기준이다. 실제 카메라는 드롭아웃과 노이즈가 있어')
    print('  유효점 수가 줄어드는 대신 드라이버 자체가 CPU 를 더 쓴다.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
