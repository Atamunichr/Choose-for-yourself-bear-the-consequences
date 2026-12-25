"""Exclusive control with explicit, expiring sessions. No ROS dependency."""
import secrets
import threading
import time


class DriveGate:
    def __init__(self, state):
        self.state = state
        self.lock = threading.RLock()
        self.owner = None
        self.deadline = 0
        self.problem = "正在检查底盘"
        self.sequence = 0
        self.battery = None
        self.echo = (0, None)

    def stop(self):
        with self.lock:
            self.owner = None
            self.state.set_command(0, 0, 0)

    def check(self):
        with self.lock:
            if self.owner and (time.monotonic() >= self.deadline or self.problem):
                self.stop()
            return bool(self.owner)

    def arm(self):
        with self.lock:
            if self.check() or self.problem:
                raise ValueError(self.problem or "另一页面已接管")
            self.state.set_command(0, 0, 0)
            self.owner = secrets.token_hex(16)
            self.deadline = time.monotonic() + .5
            self.sequence = 0
            return self.owner

    def command(self, data):
        with self.lock:
            if not self.check() or data.get("owner") != self.owner:
                raise ValueError("未接管或已超时")
            seq = data.get("seq")
            if type(seq) is not int or seq <= self.sequence:
                raise ValueError("过期指令")
            try:
                self.state.set_command(data["vx"], data["vy"], data["wz"],
                                       min(float(data.get("max_linear", .1)), .2),
                                       min(float(data.get("max_angular", .5)), .5))
            except (KeyError, ValueError, TypeError, OverflowError):
                self.stop()
                raise ValueError("无效指令")
            self.sequence = seq
            self.deadline = time.monotonic() + .5
