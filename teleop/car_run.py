"""Container supervisor. Only called from the explicitly confirmed vehicle launcher."""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from contextlib import suppress

SPEED = ("/controller/cmd_vel", "/app/cmd_vel", "/cmd_vel")
MOTORS = "/ros_robot_controller/set_motor"


def drivers(node, allow):
    if any(node.count_publishers(t) for t in SPEED) or node.count_publishers(
        "/patrol/status"
    ):
        raise RuntimeError("已有速度或巡逻发布者，请先与操作者确认。不会接管。")
    names = set(node.get_node_names())
    if names & {"mentorpi_teleop_web", "lk_personal_map"}:
        raise RuntimeError("已有遥控实例")
    commands = []
    chassis = any(node.count_subscribers(t) for t in SPEED) or node.count_publishers(
        MOTORS
    )
    if not chassis and not names & {
        "odom_publisher",
        "ros_robot_controller",
        "ekf_filter_node",
    }:
        if allow:
            commands.append(["ros2", "launch", "controller", "controller.launch.py"])
        else:
            print("没有底盘驱动，保持只读。", flush=True)
    if (
        allow
        and not node.count_publishers("/scan_raw")
        and not node.count_publishers("/scan")
        and not names & {"MS200", "oradar_scan", "lidar_filter"}
    ):
        commands.append(["ros2", "launch", "peripherals", "lidar.launch.py"])
    return commands


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.node import Node
    from threading import Event

    stop = Event()
    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    active = []
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Node("lk_start_check")

    def start(args):
        child = subprocess.Popen(args, start_new_session=True, stdin=subprocess.DEVNULL)
        active.append(child)
        return child

    try:
        if stop.wait(3):
            return
        commands = drivers(n, "--drivers" in sys.argv)
        for cmd in commands:
            if stop.is_set():
                return
            start(cmd)
        if commands and stop.wait(6):
            return
        if any(p.poll() is not None for p in active):
            print("部分驱动未启动，检查日志。")
        if any(n.count_publishers(t) for t in SPEED):
            raise RuntimeError("已有遥控源，停止启动")
        web = start([sys.executable, "-Bu", "teleop_web.py", "--port", "18765"])
        mapper = start([sys.executable, "-Bu", "mapper.py"])
        print("LK_DASHBOARD_READY", flush=True)
        while not stop.wait(1):
            if web.poll() is not None:
                break
            if mapper and mapper.poll() is not None:
                print("地图模块退出，保留手动驾驶。", flush=True)
                mapper = None
            if (
                not Path("lease").exists()
                or time.time() - Path("lease").stat().st_mtime > 45
            ):
                break
    finally:
        for p in reversed(active):
            if p.poll() is None:
                with suppress(ProcessLookupError, subprocess.TimeoutExpired):
                    os.killpg(p.pid, signal.SIGINT)
                    p.wait(timeout=6)
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
