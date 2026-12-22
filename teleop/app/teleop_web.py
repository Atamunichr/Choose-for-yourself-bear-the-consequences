#!/usr/bin/env python3
"""MentorPi 麦轮小车的网页手动遥控。

实车只在本机监听，使用 SSH 端口转发。默认只读，点击接管才发布。
实车平移上限 0.20 m/s，转向上限 0.50 rad/s。超时释放，重新接管才能恢复。
本工具不含自动避障。首次调试请架空车轮。
"""
from __future__ import annotations

from drive_gate import DriveGate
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
    from std_msgs.msg import UInt16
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
    gate = None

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
        elif path in ("/motion.js", "/control.js", "/panel.css", "/atlas.js"):
            mime = "text/css" if path.endswith(".css") else "text/javascript"
            self._send(200, self.html_path.with_name(path[1:]).read_bytes(), mime+"; charset=utf-8")
        elif path == "/api/status":
            vx, vy, wz, max_linear, max_angular = self.state.snapshot()
            self._json(200, {
                "ok": True,
                "vx": round(vx, 4),
                "vy": round(vy, 4),
                "wz": round(wz, 4),
                "max_linear": round(max_linear, 4),
                "max_linear_limit": .2 if self.gate else MAX_LINEAR_LIMIT,
                "max_angular": round(max_angular, 4),
                "max_angular_limit": .5 if self.gate else MAX_ANGULAR_LIMIT,
                "topic": CMD_TOPIC,
                "live": self.gate is not None,
                "sonar_raw": self.gate.echo[1] if self.gate and time.monotonic()-self.gate.echo[0]<1 else None,
                "armed": self.gate.check() if self.gate else False,
                "problem": self.gate.problem if self.gate else "",
                "battery": self.gate.battery if self.gate else None,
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

        if not isinstance(data, dict):
            self._json(400, {"error": "需要 JSON 对象"})
            return
        if self.gate and path in ("/api/arm", "/api/stop", "/api/cmd"):
            host = self.headers.get("Host", "")
            if (host.split(":")[0] not in ("127.0.0.1", "localhost")
                    or self.headers.get("Origin") != "http://" + host):
                self._json(403, {"error": "仅允许本机页面"})
                return
            try:
                if path == "/api/arm":
                    self._json(200, {"ok": True, "owner": self.gate.arm()})
                    return
                if path == "/api/stop":
                    self.gate.stop()
                else:
                    self.gate.command(data)
                self._json(200, {"ok": True})
            except ValueError as exc:
                self._json(409, {"error": str(exc)})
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


def make_http_server(state, html_path, bind="127.0.0.1", port=8000, gate=None):
    handler = type("BoundTeleopHandler", (TeleopHandler,), {
        "state": state, "gate": gate,
        "html_path": Path(html_path),
    })
    server = ThreadingHTTPServer((bind, int(port)), handler)
    server.daemon_threads = True
    return server


class TeleopNode(Node):
    """把 TeleopState 以 20Hz 发布到 /controller/cmd_vel。"""

    def __init__(self, gate):
        super().__init__("mentorpi_teleop_web")
        self.gate = gate
        self.publisher = None
        self.gate.echo = (0, None)
        self.create_subscription(UInt16, "/ros_robot_controller/ultrasonic/get_distance", self.echo, 1)
        self.last_power = 0
        self.last_check = 0
        self.zeros = 0
        self.create_subscription(UInt16, "/ros_robot_controller/battery", self.power, 1)
        self.timer = self.create_timer(1.0 / LOOP_HZ, self._on_timer)

    def echo(self, msg):
        self.gate.echo = (time.monotonic(), msg.data)

    def power(self, msg):
        if msg.data > 0:
            self.last_power = time.monotonic()
            self.gate.battery = msg.data

    def inspect(self):
        if time.monotonic()-self.last_power > 3:
            self.gate.battery = None
            return "等待底盘电池数据"
        targets = self.get_subscriptions_info_by_topic(CMD_TOPIC)
        if len(targets) != 1 or targets[0].node_name != "odom_publisher":
            return "底盘订阅异常"
        if self.count_publishers("/app/cmd_vel") or self.count_publishers("/cmd_vel") or self.count_publishers(CMD_TOPIC) > int(self.publisher is not None):
            return "有其他速度发布者"
        motors = self.get_publishers_info_by_topic("/ros_robot_controller/set_motor")
        if len(motors) != 1 or motors[0].node_name != "odom_publisher":
            return "电机控制源异常"
        return ""

    def _on_timer(self):
        with self.gate.lock:
            now = time.monotonic()
            if now-self.last_check >= .2:
                self.gate.problem = self.inspect()
                self.last_check = now
            if not self.gate.check():
                if self.publisher is not None:
                    self.publish_zero()
                    self.zeros += 1
                    if self.zeros >= 4:
                        self.destroy_publisher(self.publisher)
                        self.publisher = None
                return
            self.zeros = 0
            if self.publisher is None:
                self.publisher = self.create_publisher(Twist, CMD_TOPIC, 1)
            self.send(*twist_for(*self.gate.state.snapshot()))

    def send(self, lx, ly, az):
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
    parser.add_argument("--bind", default="127.0.0.1", help="HTTP 监听地址")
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
    gate = None if args.dry_run else DriveGate(state)
    if gate and args.bind != "127.0.0.1":
        raise SystemExit("实车仅允许回环地址，请用 SSH 端口转发")
    server = make_http_server(state, html_path, args.bind, args.port, gate)
    thread = threading.Thread(target=server.serve_forever, name="teleop-http", daemon=True)
    thread.start()
    print(f"[teleop] http://{args.bind}:{args.port}/", flush=True)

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
        node = TeleopNode(gate)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if node.publisher is not None:
                node.publish_zero()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        server.shutdown()
        server.server_close()
        print("[teleop] 已停止并发送全 0。", flush=True)


if __name__ == "__main__":
    main()
