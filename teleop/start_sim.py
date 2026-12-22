#!/usr/bin/env python3
"""一键启动本地离线仿真：启动 --dry-run HTTP 服务，等它就绪后自动打开 /sim。

通常由同目录的 start_sim.bat 双击调用；也可以手动运行::

    python start_sim.py
    python start_sim.py --no-browser
    python start_sim.py --port 8001

这个脚本只启动本机模拟，不会连接真车或 ROS。
"""
from __future__ import annotations

import argparse
import socket
import sys
import threading
import time
import urllib.request
import webbrowser
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import teleop_web


def _find_free_port(start=8000, end=8020):
    """从 8000 起找一个没有被占用的本机端口。"""
    for port in range(start, end + 1):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            try:
                s.bind(("127.0.0.1", port))
            except OSError:
                continue
            return port
    raise SystemExit("找不到空闲端口（8000-8020 都被占用了）")


def _wait_then_open(url, timeout=15.0):
    """等服务真的能回答 /api/status 后再打开浏览器。"""
    root = url.rsplit("/", 1)[0]   # http://127.0.0.1:8000
    status_url = root + "/api/status"
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with urllib.request.urlopen(status_url, timeout=0.4) as res:
                if res.status == 200:
                    break
        except Exception:
            time.sleep(0.1)
    webbrowser.open(url)


def main(argv=None):
    parser = argparse.ArgumentParser(description="启动本地离线仿真并打开浏览器")
    parser.add_argument("--port", type=int, default=None, help="首选端口（默认自动找 8000 起）")
    parser.add_argument("--no-browser", action="store_true", help="只启动服务，不自动开浏览器")
    args = parser.parse_args(argv)

    port = args.port if args.port is not None else _find_free_port()
    url = "http://127.0.0.1:%d/sim" % port

    print("[start_sim] 本地仿真地址: %s" % url, flush=True)
    print("[start_sim] 关掉这个窗口或按 Ctrl+C 就停止服务。", flush=True)
    if not args.no_browser:
        threading.Thread(target=_wait_then_open, args=(url,), daemon=True).start()

    teleop_web.main(["--dry-run", "--bind", "127.0.0.1", "--port", str(port)])


if __name__ == "__main__":
    main()
