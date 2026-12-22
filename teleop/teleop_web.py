#!/usr/bin/env python3
"""MentorPi 麦轮小车的网页手动遥控。

用法（在树莓派上的 ROS 2 容器里，先 source ~/init_env.sh）::

    python3 teleop_web.py

浏览器打开 http://<树莓派地址>:8000/ 即可看到左右两个虚拟摇杆。

后端做两件事：
  1. 标准库 HTTP 服务器提供页面；页面每 50ms POST 一组 -1~1 的归一化指令。
  2. rclpy 节点以 20Hz 向 /controller/cmd_vel 发 geometry_msgs/Twist。

指令约定（页面已经做好方向/混合，服务端只做归一化和限幅）：
  vx: +1 前进，-1 后退        -> linear.x = vx * max_linear（m/s）
  vy: +1 向左，-1 向右        -> linear.y = vy * max_linear（m/s）
  wz: +1 左转，-1 右转        -> angular.z = wz * max_angular（rad/s）
  线速度向量 (vx, vy) 的模长若大于 1，会被缩放到 1，因此总平移速度 <= max_linear。

页面可以调：
  * 左摇杆混合强度（0=只取主方向，1=全程平滑过渡）
  * 右摇杆 8 方向平移（前后左右 + 4 斜向）
  * 同时推两个摇杆是否叠加
  * 最大线速度 max_linear（滑块上限 0.50 m/s，默认 0.10；任务书正式运行 ≤0.2 m/s）
  * 最大角速度 max_angular（滑块 0.05~2.00 rad/s，默认 0.50）

安全设计：
  * 线速度/角速度上限都可调；线速度滑块最高 0.50 m/s（注意：任务书要求正式运行 <= 0.2 m/s）。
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
DEFAULT_MAX_LINEAR = 0.10   # m/s，网页滑块的默认值
MAX_LINEAR_LIMIT = 0.50     # m/s，滑块上限（注意任务书正式运行要求 <=0.2 m/s）
DEFAULT_MAX_ANGULAR = 0.50  # rad/s，网页滑块默认值
MAX_ANGULAR_LIMIT = 2.00    # rad/s，滑块上限（厂家教程建议 -2~2）
COMMAND_TIMEOUT = 0.5       # s，多久没收到网页指令就自动停车
LOOP_HZ = 20                # 发布 Twist 的频率

try:  # 允许在没装 ROS 的 Windows 电脑上做不依赖 ROS 的测试（--dry-run / unittest）
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.node import Node
except ImportError:  # pragma: no cover - 取决于运行环境
    rclpy = None
    Twist = None
    Node = object


def _finite_float(value, name):
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ValueError("%s 必须是数字" % name)
    if not math.isfinite(number):
        raise ValueError("%s 必须是有限数字" % name)
    return number


def _clamp_unit(value, name="value"):
    """把归一化分量限制在 -1~1。"""
    number = _finite_float(value, name)
    return max(-1.0, min(1.0, number))


def clamp_max_linear(value):
    """最大线速度滑块范围 0 ~ 0.50 m/s（任务书正式运行要求 <=0.2 m/s）。"""
    return max(0.0, min(MAX_LINEAR_LIMIT, _finite_float(value, "max_linear")))


def clamp_max_angular(value):
    """最大角速度滑块范围 0 ~ 2.00 rad/s（厂家教程建议 -2~2）。"""
    return max(0.0, min(MAX_ANGULAR_LIMIT, _finite_float(value, "max_angular")))


def sanitize_command(vx, vy, wz):
    """校验 -1~1 的归一化指令；把 (vx, vy) 的模长限制在 1 以内。"""
    vx = _clamp_unit(vx, "vx")
    vy = _clamp_unit(vy, "vy")
    wz = _clamp_unit(wz, "wz")
    norm = math.hypot(vx, vy)
    if norm > 1.0:
        vx /= norm
        vy /= norm
    return (vx, vy, wz)


def twist_for(vx, vy, wz, max_linear=DEFAULT_MAX_LINEAR, max_angular=DEFAULT_MAX_ANGULAR):
    """把归一化 (vx, vy, wz) 映射成 Twist 的 (linear.x, linear.y, angular.z)。

    正负号来自厂家运动控制教程：+x 前进，+y 机器人左边，+z 左转（逆时针）。
    总平移速度的模长永远不超过 max_linear。
    """
    vx, vy, wz = sanitize_command(vx, vy, wz)
    max_linear = clamp_max_linear(max_linear)
    max_angular = clamp_max_angular(max_angular)
    return (vx * max_linear, vy * max_linear, wz * max_angular)


class TeleopState:
    """线程安全的「最近一次网页指令」保存处。

    HTTP 线程写，ROS 定时器线程读。超过 timeout 没有新指令就视作全 0。
    """

    def __init__(self, timeout=COMMAND_TIMEOUT):
        self._lock = threading.Lock()
        self._timeout = float(timeout)
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._max_linear = DEFAULT_MAX_LINEAR
        self._max_angular = DEFAULT_MAX_ANGULAR
        self._updated_at = 0.0

    def set_command(self, vx, vy, wz, max_linear=None, max_angular=None, now=None):
        vx, vy, wz = sanitize_command(vx, vy, wz)
        new_max_linear = None if max_linear is None else clamp_max_linear(max_linear)
        new_max_angular = None if max_angular is None else clamp_max_angular(max_angular)
        when = time.monotonic() if now is None else float(now)
        with self._lock:
            self._vx = vx
            self._vy = vy
            self._wz = wz
            if new_max_linear is not None:
                self._max_linear = new_max_linear
            if new_max_angular is not None:
                self._max_angular = new_max_angular
            self._updated_at = when

    def snapshot(self, now=None):
        """返回当前应执行的 (vx, vy, wz, max_linear, max_angular)；看门狗超时则运动分量为 0。"""
        when = time.monotonic() if now is None else float(now)
        with self._lock:
            if when - self._updated_at > self._timeout:
                return (0.0, 0.0, 0.0, self._max_linear, self._max_angular)
            return (self._vx, self._vy, self._wz, self._max_linear, self._max_angular)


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
            vx, vy, wz, max_linear, max_angular = self.state.snapshot()
            self._json(200, {
                "ok": True,
                "vx": round(vx, 4),
                "vy": round(vy, 4),
                "wz": round(wz, 4),
                "max_linear": round(max_linear, 4),
                "max_linear_limit": MAX_LINEAR_LIMIT,
                "max_angular": round(max_angular, 4),
                "max_angular_limit": MAX_ANGULAR_LIMIT,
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
            vx = data.get("vx", 0.0)
            vy = data.get("vy", 0.0)
            wz = data.get("wz", 0.0)
            max_linear = data.get("max_linear")  # 缺省时保留上一次的设置
            max_angular = data.get("max_angular")
            try:
                self.state.set_command(vx, vy, wz, max_linear, max_angular)
            except (TypeError, ValueError) as exc:
                self._json(400, {"ok": False, "error": str(exc)})
                return
            self._json(200, {"ok": True})
        elif path == "/api/stop":
            self.state.set_command(0.0, 0.0, 0.0)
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
        vx, vy, wz, max_linear, max_angular = self.state.snapshot()
        lx, ly, az = twist_for(vx, vy, wz, max_linear, max_angular)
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
                    print("[teleop] vx=%.2f vy=%.2f wz=%.2f max_lin=%.2f max_ang=%.2f" % current, flush=True)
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
