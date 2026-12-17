#!/usr/bin/env python3
"""MentorPi 麦轮小车的网页手动遥控。

用法（在树莓派上的 ROS 2 容器里，先 source ~/init_env.sh）::

    python3 teleop_web.py

浏览器打开 http://<树莓派地址>:8000/ 即可看到左右两个虚拟摇杆。

后端只做两件事：
  1. 用标准库 HTTP 服务器提供页面；页面每 50ms POST 一个方向 + 幅度。
  2. 用一个 rclpy 节点以 20Hz 向 /controller/cmd_vel 发 geometry_msgs/Twist。

安全设计：
  * 只接受单个方向，不在服务端组合 vx / vy / wz。
  * 幅度限制在 0~1，线速度/角速度都有上限。
  * 超过 COMMAND_TIMEOUT 秒没有新指令，自动发全 0。
  * 页面松手、失焦、关闭时会发 stop；服务端看门狗兜底。
  * 退出时再补发一次全 0（Ctrl+C 退出）。

注意：这是手动遥控小工具，不接雷达避障。任何一次实车测试前，
先把车轮架空；车旁要有人，准备按急停。
"""
from __future__ import annotations

import argparse
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

CMD_TOPIC = "/controller/cmd_vel"
MAX_LINEAR = 0.10     # m/s，前进/后退/平移的绝对值上限（改这里）
MAX_ANGULAR = 0.50    # rad/s，原地转向的绝对值上限（改这里）
COMMAND_TIMEOUT = 0.5  # s，多久没收到网页指令就自动停车
LOOP_HZ = 20           # 发布 Twist 的频率

VALID_DIRECTIONS = (
    "forward",       # 左摇杆上：linear.x = +
    "backward",      # 左摇杆下：linear.x = -
    "turn_left",     # 左摇杆左：angular.z = +
    "turn_right",    # 左摇杆右：angular.z = -
    "strafe_left",   # 右摇杆左：linear.y = +
    "strafe_right",  # 右摇杆右：linear.y = -
    "stop",
)

try:  # 允许在没装 ROS 的 Windows 电脑上做不依赖 ROS 的测试（--dry-run / unittest）
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
except ImportError:  # pragma: no cover - 取决于运行环境
    rclpy = None
    Twist = None
    Node = object


def _clamp_magnitude(value):
    """把 UI 传来的 0~1 幅度变成合法 float；非法值抛 ValueError。"""
    try:
        magnitude = float(value)
    except (TypeError, ValueError):
        raise ValueError("magnitude 必须是 0~1 的数字")
    if not math.isfinite(magnitude):
        raise ValueError("magnitude 必须是有限数字")
    return max(0.0, min(1.0, magnitude))


def twist_for(direction, magnitude):
    """把「方向 + 0~1 幅度」映射成 Twist 的 (linear.x, linear.y, angular.z)。

    一次只有一个方向非零。正负号来自厂家运动控制教程：
      +x 前进，+y 机器人左边，+z 左转（逆时针）。
    """
    magnitude = _clamp_magnitude(magnitude)
    if direction == "forward":
        return (MAX_LINEAR * magnitude, 0.0, 0.0)
    if direction == "backward":
        return (-MAX_LINEAR * magnitude, 0.0, 0.0)
    if direction == "turn_left":
        return (0.0, 0.0, MAX_ANGULAR * magnitude)
    if direction == "turn_right":
        return (0.0, 0.0, -MAX_ANGULAR * magnitude)
    if direction == "strafe_left":
        return (0.0, MAX_LINEAR * magnitude, 0.0)
    if direction == "strafe_right":
        return (0.0, -MAX_LINEAR * magnitude, 0.0)
    if direction == "stop":
        return (0.0, 0.0, 0.0)
    raise ValueError("未知方向: %r" % (direction,))


class TeleopState:
    """线程安全的「最近一次网页指令」保存处。

    HTTP 线程写，ROS 定时器线程读。超过 timeout 没有新指令就视作 stop。
    """

    def __init__(self, timeout=COMMAND_TIMEOUT):
        self._lock = threading.Lock()
        self._timeout = float(timeout)
        self._direction = "stop"
        self._magnitude = 0.0
        self._updated_at = 0.0

    def set_command(self, direction, magnitude, now=None):
        if direction not in VALID_DIRECTIONS:
            raise ValueError("未知方向: %r" % (direction,))
        magnitude = _clamp_magnitude(magnitude)
        if direction == "stop":
            magnitude = 0.0
        when = time.monotonic() if now is None else float(now)
        with self._lock:
            self._direction = direction
            self._magnitude = magnitude
            self._updated_at = when

    def snapshot(self, now=None):
        """返回当前应执行的 (direction, magnitude)，看门狗超时就返回 stop。"""
        when = time.monotonic() if now is None else float(now)
        with self._lock:
            if when - self._updated_at > self._timeout:
                return ("stop", 0.0)
            return (self._direction, self._magnitude)


class TeleopHandler(BaseHTTPRequestHandler):
    """HTTP 页面 + JSON 接口。state / html_path 由 make_http_server 绑定。"""

    protocol_version = "HTTP/1.1"
    state = None
    html_path = None

    def log_message(self, fmt, *args):  # 20Hz 的 POST 不刷屏
        return

    def _send(self, status, body, content_type="text/plain; charset=utf-8"):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if body:
            self.wfile.write(body)

    def _json(self, status, payload):
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self._send(status, body, "application/json; charset=utf-8")

    def do_GET(self):  # noqa: N802 - BaseHTTPRequestHandler 的命名约定
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html", "/teleop.html", "/sim", "/sim/"):
            try:
                body = self.html_path.read_bytes()
            except OSError:
                self._json(500, {"ok": False, "error": "teleop.html 不存在"})
                return
            self._send(200, body, "text/html; charset=utf-8")
        elif path == "/api/status":
            direction, magnitude = self.state.snapshot()
            self._json(200, {
                "ok": True,
                "direction": direction,
                "magnitude": round(magnitude, 4),
                "max_linear": MAX_LINEAR,
                "max_angular": MAX_ANGULAR,
                "topic": CMD_TOPIC,
            })
        elif path == "/favicon.ico":
            self._send(204, b"")
        else:
            self._json(404, {"ok": False, "error": "not found"})

    def _read_json_body(self):
        """读完整个请求体；HTTP/1.1 keep-alive 下不能留残余字节。"""
        header = self.headers.get("Content-Length")
        try:
            length = int(header) if header is not None else 0
        except ValueError:
            raise ValueError("Content-Length 无效")
        if length < 0 or length > 4096:
            self.close_connection = True
            raise ValueError("请求体过大或无效")
        raw = self.rfile.read(length) if length else b""
        if not raw:
            return {}
        try:
            return json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            raise ValueError("请求体不是合法 JSON")

    def do_POST(self):  # noqa: N802
        path = self.path.split("?", 1)[0]
        try:
            data = self._read_json_body()
        except ValueError as exc:
            self._json(400, {"ok": False, "error": str(exc)})
            return

        if path == "/api/cmd":
            direction = data.get("direction", "stop")
            magnitude = data.get("magnitude", 0.0)
            try:
                self.state.set_command(direction, magnitude)
            except (TypeError, ValueError) as exc:
                self._json(400, {"ok": False, "error": str(exc)})
                return
            self._json(200, {"ok": True})
        elif path == "/api/stop":
            self.state.set_command("stop", 0.0)
            self._json(200, {"ok": True})
        else:
            self._json(404, {"ok": False, "error": "not found"})


def make_http_server(state, html_path, bind="0.0.0.0", port=8000):
    handler = type("BoundTeleopHandler", (TeleopHandler,), {
        "state": state,
        "html_path": Path(html_path),
    })
    server = ThreadingHTTPServer((bind, int(port)), handler)
    server.daemon_threads = True
    return server


class TeleopNode(Node):
    """把 TeleopState 以 20Hz 发布到 /controller/cmd_vel。"""

    def __init__(self, state):
        super().__init__("mentorpi_teleop_web")
        self.state = state
        self.publisher = self.create_publisher(Twist, CMD_TOPIC, 10)
        self.timer = self.create_timer(1.0 / LOOP_HZ, self._on_timer)
        self.get_logger().info("teleop 发布话题: %s" % CMD_TOPIC)

    def _on_timer(self):
        direction, magnitude = self.state.snapshot()
        lx, ly, az = twist_for(direction, magnitude)
        msg = Twist()
        msg.linear.x = float(lx)
        msg.linear.y = float(ly)
        msg.angular.z = float(az)
        self.publisher.publish(msg)

    def publish_zero(self):
        try:
            self.publisher.publish(Twist())
        except Exception:
            pass


def main(argv=None):
    parser = argparse.ArgumentParser(description="MentorPi 麦轮网页手动遥控")
    parser.add_argument("--bind", default="0.0.0.0", help="HTTP 监听地址（默认 0.0.0.0）")
    parser.add_argument("--port", type=int, default=8000, help="HTTP 端口（默认 8000）")
    parser.add_argument("--dry-run", action="store_true",
                        help="不连接 ROS，只起 HTTP 页面，用于在电脑上测试")
    args = parser.parse_args(argv)

    html_path = Path(__file__).resolve().with_name("teleop.html")
    if not html_path.is_file():
        raise SystemExit("找不到 teleop.html: %s" % html_path)

    if not args.dry_run and rclpy is None:
        raise SystemExit(
            "导入 rclpy 失败。请在树莓派上的 ROS 2 容器里先执行 source ~/init_env.sh 再运行。"
        )

    state = TeleopState()
    server = make_http_server(state, html_path, args.bind, args.port)
    thread = threading.Thread(target=server.serve_forever, name="teleop-http", daemon=True)
    thread.start()
    print("[teleop] 页面: http://<树莓派地址>:%d/  （例如 http://192.168.149.1:%d/）"
          % (args.port, args.port), flush=True)

    if args.dry_run:
        print("[teleop] dry-run：未连接 ROS，只在终端打印收到的指令。", flush=True)
        last = None
        try:
            while True:
                time.sleep(0.2)
                current = state.snapshot()
                if current != last:
                    print("[teleop] %s  mag=%.2f" % current, flush=True)
                    last = current
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()
            server.server_close()
        return

    rclpy.init(args=None)
    node = None
    try:
        node = TeleopNode(state)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.publish_zero()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        server.shutdown()
        server.server_close()
        print("[teleop] 已停止并发送全 0。", flush=True)


if __name__ == "__main__":
    main()
