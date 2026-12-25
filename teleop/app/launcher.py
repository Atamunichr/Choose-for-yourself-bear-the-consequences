"""One local dashboard, with an optional, explicitly selected vehicle session."""
import argparse
import threading
import webbrowser
from http.server import ThreadingHTTPServer

from archive import uid
from preview import sample
from station import API, HERE, Station


class Dashboard:
    def __init__(self, root, demo, connector=None):
        self.root = root
        self.preview = Station(root / "preview", demo=demo)
        self.current = self.preview
        self.history = Station(root / "sessions")
        self.history.frame = {"kind": "history"}
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.worker = None
        self.connector = connector
        self.state = "offline"
        self.page = uid()
        self.message = ""

    def load_history(self):
        items = self.history.lib.listing()["items"]
        frame = self.history.lib.get(items[0]["id"]) if items else {}
        frame.update(
            kind="history",
            note="离线查看 · " + ("最近存档 #" + str(items[0]["id"]) if items else "尚无实车存档"),
        )
        self.history.frame = frame

    def info(self):
        with self.lock:
            return dict(state=self.state, message=self.message, page=self.page)

    def connect(self, mode):
        if mode not in ("reuse", "drivers"):
            raise ValueError("请选择驱动方式")
        with self.lock:
            if self.state != "offline":
                raise ValueError("已有连接任务，请勿重复启动")
            self.cancel.clear()
            self.state = "connecting"
            self.message = "正在连接，请留意启动窗口的 SSH 登录提示"
            self.worker = threading.Thread(target=self._run, args=(mode,), daemon=True)
            self.worker.start()

    def _run(self, mode):
        problem = ""
        try:
            run = self.connector
            if run is None:
                from start_car import run
            run(mode == "drivers", self.cancel, self._online)
            if not self.cancel.is_set():
                problem = "连接已断开，请确认车轮停止。"
        except Exception as exc:
            print("连接提示", exc, flush=True)
            problem = str(exc)
        finally:
            with self.lock:
                self.current = self.preview
                self.page = uid()
                self.state = "offline"
                self.message = problem

    def _online(self, done):
        with self.lock:
            if self.cancel.is_set() or done.is_set():
                return
            live = Station(self.root / "sessions", live=True)
            live.disconnected = done
            self.current = live
            self.page = uid()
            self.state = "online"
            self.message = ""
        try:
            for job in (live.poll, live.autosave):
                threading.Thread(target=job, daemon=True).start()
            while not done.wait(0.1) and not self.cancel.is_set():
                pass
        finally:
            with self.lock:
                self.state = "closing"
                self.message = "正在结束会话并保存地图"
                self.current = self.preview
            if not done.is_set():
                try:
                    live.control("/api/stop", {})
                except Exception as exc:
                    print("停车请求未确认，请现场检查", exc, flush=True)
            live.shutdown()

    def disconnect(self):
        with self.lock:
            if self.state in ("online", "connecting"):
                self.state = "closing"
                self.message = "正在断开，请等待清理完成"
                self.cancel.set()

    def shutdown(self):
        self.disconnect()
        if self.worker:
            self.worker.join(timeout=110)


def main(argv=None):
    parser = argparse.ArgumentParser(description="MentorPi 个人驾驶台")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--step", action="store_true", help="离线启动，由网页选择连接")
    mode.add_argument("--auto", action="store_true", help="连接并按需启动驱动")
    opt = parser.parse_args(argv)
    try:
        server = ThreadingHTTPServer(("127.0.0.1", 18880), API)
    except OSError as exc:
        raise SystemExit("本机 18880 端口不可用。若已启动驾驶台，请在原网页选择连接，或关闭原窗口重试。") from exc
    try:
        demo = sample(None)
    except Exception as exc:
        print("无法读取样例", exc)
        demo = dict(kind="demo", note="本地样例不可用")
    app = Dashboard(HERE.parent / "maps", demo)
    server.dashboard = app
    url = "http://127.0.0.1:18880/"
    print("驾驶台", url, "  退出请按 Ctrl+C", flush=True)
    try:
        if opt.auto:
            print("自动连接实车，按需启动驱动。请确保独占小车且车轮架空。", flush=True)
            app.connect("drivers")
        else:
            print("离线模式。只有在网页确认连接后才会访问小车。", flush=True)
        webbrowser.open(url)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        app.shutdown()


if __name__ == "__main__":
    main()
