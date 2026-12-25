"""Read-only ROS bridge for the temporary SSH session. No motor or driver setup."""
import base64
import json
import math
import hashlib
import tempfile
import os
import select
import signal
import subprocess
import sys
import time
import zlib
from pathlib import Path

from .live import attach


def check_inputs(node):
    for topic, expected in (('/scan_raw', 'sensor_msgs/msg/LaserScan'),
                            ('/patrol/status', 'std_msgs/msg/String')):
        sources = node.get_publishers_info_by_topic(topic)
        if len(sources) != 1 or sources[0].topic_type != expected:
            raise RuntimeError(f'{topic} 需要一个 {expected} 发布者，请确认雷达和总控已启动')
    if (node.count_publishers('/lk_map/grid') or node.count_publishers('/lk_map/pose')
            or ('slam_toolbox', '/lk_map') in node.get_node_names_and_namespaces()
            or 'lk_personal_map' in node.get_node_names()):
        raise RuntimeError('已有建图服务或个人遥控会话，请勿重复启动')


def packet(body):
    return b'LK_MAP ' + base64.b64encode(zlib.compress(body, 2)) + b'\n'


def stop_worker(proc):
    if proc and proc.poll() is None:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(proc.pid, sig)
                proc.wait(timeout=5)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue


def restore_args(saved):
    if not saved:
        return []
    xyz = saved['pose']
    if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
        raise ValueError('起始位置无效')
    for ext in ('posegraph', 'data'):
        data = zlib.decompress(base64.b64decode(saved[ext], validate=True))
        if not data:
            raise ValueError('续建文件为空')
        Path('restore.' + ext).write_bytes(data)
    return ['-p', 'map_file_name:=' + str(Path('restore').resolve()),
            '-p', 'map_start_pose:=' + json.dumps(xyz)]


def graph_packets(key, prefix):
    """Yield one compressed block per spin so normal mapping can continue."""
    for ext in ('posegraph', 'data'):
        digest = hashlib.sha256()
        with open(str(prefix)+'.'+ext, 'rb') as file:
            while chunk := file.read(65536):
                digest.update(chunk)
                yield f'LK_PART {key} {ext} '.encode()+base64.b64encode(zlib.compress(chunk, 2))+b'\n'
            if not file.tell():
                raise ValueError('空位姿图')
        yield f'LK_SUM {key} {ext} {digest.hexdigest()}\n'.encode()


class GraphWriter:
    def __init__(self, node):
        self.job = None
        self.client = None
        try:
            from slam_toolbox.srv import SerializePoseGraph
            self.request = SerializePoseGraph.Request
            self.client = node.create_client(SerializePoseGraph, '/lk_map/slam_toolbox/serialize_map')
        except ImportError:
            pass

    def start(self, key, segment, view):
        if (self.job or not self.client or not self.client.service_is_ready()
                or segment != view.segment or not view.points):
            print('LK_FAIL', key, flush=True)
            return
        self.job = self.save(key, segment, view)

    def save(self, key, segment, view):
        try:
            with tempfile.TemporaryDirectory(dir='.') as folder:
                req = self.request()
                req.filename = str((Path(folder)/'scene').resolve())
                future = self.client.call_async(req)
                deadline = time.monotonic()+25
                while not future.done() and time.monotonic() < deadline:
                    yield
                if not future.done() or future.result().result != 0 or segment != view.segment:
                    raise ValueError('位姿图服务失败或定位已重置')
                for line in graph_packets(key, req.filename):
                    sys.stdout.buffer.write(line)
                    sys.stdout.buffer.flush()
                    yield
                print('LK_DONE', key, flush=True)
        except Exception as exc:
            print('位姿图未保存', exc, file=sys.stderr)
            print('LK_FAIL', key, flush=True)

    def step(self):
        if self.job and next(self.job, False) is False:
            self.job = None


def main(saved=None):
    import rclpy
    from ament_index_python.packages import get_package_prefix

    rclpy.init()
    node = rclpy.create_node('lk_map_view')
    proc = None
    try:
        exe = Path(get_package_prefix('slam_toolbox')) / 'lib/slam_toolbox/async_slam_toolbox_node'
        if not exe.is_file():
            raise RuntimeError('容器未找到 slam_toolbox 异步建图程序')
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        check_inputs(node)
        view = attach(node)
        if node.get_parameter('use_sim_time').value:
            raise RuntimeError('实车建图需要系统时钟')
        # Never start a child after losing the parent session.
        if select.select([0], [], [], 0)[0] and not os.read(0, 4096):
            return
        extra = restore_args(saved)
        writer = GraphWriter(node)
        commands = b''
        proc = subprocess.Popen([
            str(exe), '--ros-args', '-r', '__ns:=/lk_map', '-r', '__node:=slam_toolbox',
            '-r', 'pose:=/lk_map/pose', '--params-file', str(Path('config/lk_mapping.yaml').resolve()),
            '-p', 'use_sim_time:=false', *extra
        ], stdin=subprocess.DEVNULL, stdout=sys.stderr, start_new_session=True)
        last_ping = time.monotonic()
        previous = view.body
        print('LK_READY', flush=True)
        while rclpy.ok() and time.monotonic() - last_ping < 15:
            if proc.poll() is not None:
                raise RuntimeError('建图进程已退出，请检查上方 ROS 日志')
            if select.select([0], [], [], 0)[0]:
                raw = os.read(0, 4096)
                if not raw:
                    break
                last_ping = time.monotonic()
                commands += raw
                while b'\n' in commands:
                    line, commands = commands.split(b'\n', 1)
                    if line.startswith(b'G '):
                        key, segment = map(int, line[2:].split())
                        writer.start(key, segment, view)
            rclpy.spin_once(node, timeout_sec=.01 if writer.job else .1)
            if saved and view.points:
                x, y, a = saved['pose']
                q = view.points[0]
                if math.hypot(q[1]-x, q[2]-y) > .5 or abs(math.remainder(q[3]-a, math.tau)) > .5:
                    raise RuntimeError('重定位偏差过大，请核实场地和起始位姿')
                saved = None
            writer.step()
            if previous is not view.body:
                previous = view.body
                sys.stdout.buffer.write(packet(previous))
                sys.stdout.buffer.flush()
    finally:
        stop_worker(proc)
        node.destroy_node()
        rclpy.try_shutdown()
