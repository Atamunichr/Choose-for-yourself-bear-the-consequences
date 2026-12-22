"""Read-only ROS bridge for the temporary SSH session. No motor or driver setup."""
import base64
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


def main():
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
        proc = subprocess.Popen([
            str(exe), '--ros-args', '-r', '__ns:=/lk_map', '-r', '__node:=slam_toolbox',
            '-r', 'pose:=/lk_map/pose', '--params-file', str(Path('config/lk_mapping.yaml').resolve()),
            '-p', 'use_sim_time:=false'
        ], stdin=subprocess.DEVNULL, stdout=sys.stderr, start_new_session=True)
        last_ping = time.monotonic()
        previous = view.body
        print('LK_READY', flush=True)
        while rclpy.ok() and time.monotonic() - last_ping < 15:
            if proc.poll() is not None:
                raise RuntimeError('建图进程已退出，请检查上方 ROS 日志')
            if select.select([0], [], [], 0)[0]:
                if not os.read(0, 4096):
                    break
                last_ping = time.monotonic()
            rclpy.spin_once(node, timeout_sec=.1)
            if previous is not view.body:
                previous = view.body
                sys.stdout.buffer.write(packet(previous))
                sys.stdout.buffer.flush()
    finally:
        stop_worker(proc)
        node.destroy_node()
        rclpy.try_shutdown()
