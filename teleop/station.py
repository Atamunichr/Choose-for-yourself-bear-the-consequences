"""PC dashboard. The default mode uses local recordings only."""
import argparse
import base64
import gzip
import http.client
import json
import threading
import time
import webbrowser
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit, parse_qs
from archive import Library, encode, uid

HERE = Path(__file__).resolve().parent
ASSETS = {"teleop.html", "panel.css", "motion.js", "atlas.js", "control.js"}
CONTROL = {"/api/arm", "/api/cmd", "/api/stop", "/api/status"}


def exchange(port, path, data=None, timeout=2):
    """Only local loopback to an explicitly established tunnel. No redirects or proxies."""
    con = http.client.HTTPConnection("127.0.0.1", port, timeout=timeout)
    headers = {"Content-Type": "application/json", "X-LK-Bridge": "station"}
    if port == 18765:
        headers["Origin"] = "http://127.0.0.1:18765"
    try:
        con.request(
            "GET" if data is None else "POST",
            path,
            None if data is None else encode(data),
            headers,
        )
        response = con.getresponse()
        raw = response.read()
        if response.status != 200:
            raise ValueError(json.loads(raw)["error"])
        return raw
    finally:
        con.close()


class Station:
    def __init__(self, root, live=False, demo=None):
        self.lib = Library(root)
        self.live = live
        self.disconnected = threading.Event()
        self.lock = threading.RLock()
        self.end = threading.Event()
        self.frame = demo or {}
        self.session = uid()
        self.parent = None
        self.last_saved = None
        self.error = ""
        self.last_ok = 0
        self.car_id = None
        self.frozen = False
        self.next_save = time.monotonic() + 60

    def control(self, path, obj=None):
        if self.live:
            if self.disconnected.is_set():
                raise ValueError("SSH 会话已结束")
            if path == "/api/arm":
                if not self.lock.acquire(blocking=False):
                    raise ValueError("地图正在保存或切换，请稍后再接管")
                try:
                    return json.loads(exchange(18765, path, obj, 0.38))
                finally:
                    self.lock.release()
            return json.loads(exchange(18765, path, obj, 0.38))
        if path != "/api/status":
            raise ValueError("离线预览不接受车辆指令")
        return dict(live=False, armed=False)

    def poll(self):
        while not self.end.is_set() and not self.disconnected.is_set():
            try:
                previous = self.car_id
                current = json.loads(
                    zlib.decompress(exchange(18766, "/frame", timeout=1.8))
                )
                received = time.monotonic()
                with self.lock:
                    if previous != self.car_id or time.monotonic() - received > 2:
                        continue
                    if self.car_id and self.car_id != current["session"]:
                        self.session = uid()
                        self.parent = None
                        self.last_saved = None
                    self.car_id = current["session"]
                    self.frame = current
                    self.last_ok = received
            except (
                OSError,
                ValueError,
                KeyError,
                zlib.error,
                http.client.HTTPException,
            ):
                pass
            self.end.wait(0.18)

    def view(self):
        data = dict(self.frame)
        if self.live and (
            self.disconnected.is_set() or time.monotonic() - self.last_ok > 2.5
        ):
            data.update(
                scan=[],
                hz=None,
                motion=None,
                located=False,
                ready=False,
                note="SSH 已结束" if self.disconnected.is_set() else "地图服务离线 · 仍可独立遥控",
            )
        data.update(session=self.session, warning=self.error)
        return data

    def save(self, kind, name="", memo="", force=False):
        with self.lock:
            state = dict(self.frame)
            if not state.get("grid"):
                raise ValueError("暂无可存地图")
            if not force and state["revision"] == self.last_saved:
                return None
            graph = None
            err = ""
            if (
                self.live
                and not self.disconnected.is_set()
                and state.get("ready")
                and time.monotonic() - self.last_ok < 3
            ):
                try:
                    graph = exchange(18766, "/graph", {"session": state["session"]}, 60)
                except Exception as exc:
                    err = "仅存预览，位姿图未保存：" + str(exc)
            elif self.live:
                err = "仅存预览，定位或服务不可用"
            state.update(session=self.session)
            key = self.lib.save(
                self.session, self.parent, state, kind, name, memo, graph
            )
            self.last_saved = state["revision"]
            self.error = err
            return key

    def auto(self, now):
        if not self.live or self.disconnected.is_set() or self.end.is_set():
            return
        if self.frame.get("problem"):
            if not self.frozen:
                self.save("automatic", "定位异常前的最后地图", force=True)
                self.frozen = True
        elif now >= self.next_save:
            self.next_save = now + 60
            if self.frame.get("grid"):
                self.save("automatic", force=True)
        else:
            self.frozen = False

    def autosave(self):
        while not self.end.wait(1):
            try:
                self.auto(time.monotonic())
            except Exception as exc:
                self.error = "存档失败，请检查磁盘：" + str(exc)

    def restart(self, key=None, pose=None, finish=False):
        with self.lock:
            if self.live and self.control("/api/status")["armed"]:
                raise ValueError("请先退出接管并确认小车停稳")
            payload = {"finish": True} if finish else {}
            if key is not None:
                old = self.lib.get(key)
                graph = self.lib.get(key, True)
                if not self.live or not graph or old.get("kind") != "live":
                    raise ValueError("仅可从完整实车存档续建")
                payload = dict(
                    frame=old, pose=pose, graph=base64.b64encode(graph).decode()
                )
            if not self.live:
                raise ValueError("离线预览不能启动 SLAM")
            if self.frame.get("grid"):
                self.save("automatic", "切换场景前")
            response = json.loads(exchange(18766, "/restart", payload, 60))
            self.frame = {}
            self.car_id = response["session"]
            self.session = uid()
            self.parent = key
            self.last_saved = None
            self.error = ""
            self.frozen = False
            self.next_save = time.monotonic() + 60

    def shutdown(self):
        self.end.set()
        if self.live and self.frame.get("grid"):
            self.save("automatic", "场次结束", force=True)


class API(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, value, code=200, typ="application/json"):
        raw = value if isinstance(value, bytes) else encode(value)
        self.send_response(code)
        if len(raw) > 4096 and "gzip" in self.headers.get("Accept-Encoding", ""):
            raw = gzip.compress(raw, compresslevel=2)
            self.send_header("Content-Encoding", "gzip")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Type", typ)
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def serve(self, post):
        app = self.server.station
        path = urlsplit(self.path)
        host = self.headers.get("Host", "")
        if host not in (
            "127.0.0.1:%s" % self.server.server_port,
            "localhost:%s" % self.server.server_port,
        ):
            return self.send({}, 403)
        data = None
        if post:
            if self.headers.get("Origin") != "http://" + host:
                return self.send({}, 403)
            n = int(self.headers.get("Content-Length", "0"))
            if not 0 <= n <= 8192:
                raise ValueError("无效请求")
            data = json.loads(self.rfile.read(n) or b"{}")
            if not isinstance(data, dict):
                raise ValueError("无效请求")
        p = path.path
        if p in CONTROL and post == (p != "/api/status"):
            return self.send(app.control(p, data))
        if not post:
            asset = "teleop.html" if p in ("/", "/sim", "/sim/") else p[1:]
            if asset in ASSETS:
                typ = {"js": "text/javascript", "html": "text/html", "css": "text/css"}[
                    asset.split(".")[-1]
                ]
                return self.send(
                    (HERE / asset).read_bytes(), typ=typ + "; charset=utf-8"
                )
            if p == "/api/map":
                return self.send(app.view())
            if p == "/api/versions":
                return self.send(app.lib.listing())
            if p == "/api/version":
                return self.send(app.lib.get(int(parse_qs(path.query)["id"][0])))
            if p == "/favicon.ico":
                return self.send(b"", 204)
        elif app.frame.get("kind") == "history":
            raise ValueError("离线实车地图库为只读")
        elif p == "/api/save":
            key = app.save("manual", data.get("name", ""), data.get("memo", ""), True)
            return self.send(dict(id=key, warning=app.error))
        elif p == "/api/edit":
            app.lib.edit(data["id"], data["name"])
            return self.send({})
        elif p == "/api/restart":
            app.restart(data.get("id"), data.get("pose"), data.get("finish", False))
            return self.send({})
        return self.send(dict(error="未知路径"), 404)

    def handle_method(self, post):
        try:
            self.serve(post)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as exc:
            self.send(dict(error=str(exc)), 409)

    def do_GET(self):
        self.handle_method(False)

    def do_POST(self):
        self.handle_method(True)


def serve(station, port=18880, browser=True):
    http = ThreadingHTTPServer(("127.0.0.1", port), API)
    http.station = station
    if station.live:
        for fn in (station.poll, station.autosave):
            threading.Thread(target=fn, daemon=True).start()
    url = "http://127.0.0.1:%d/" % http.server_port
    print(url, flush=True)
    if browser:
        webbrowser.open(url)
    try:
        http.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        http.server_close()
        station.shutdown()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="本机地图预览，禁用所有车端接口")
    ap.add_argument("--no-browser", action="store_true")
    ap.add_argument("--port", type=int, default=18880)
    ap.add_argument("--recording", type=Path)
    ap.add_argument("--storage", type=Path, default=HERE / "maps" / "preview")
    ap.add_argument("--history", action="store_true", help="只查看电脑上已有的实车存档")
    opt = ap.parse_args()
    if opt.history:
        offline = Station(HERE / "maps" / "sessions")
        items = offline.lib.listing()["items"]
        offline.frame = offline.lib.get(items[0]["id"]) if items else {}
        offline.frame.update(
            kind="history",
            note="离线查看 · " + ("最近存档 #" + str(items[0]["id"]) if items else "尚无实车存档"),
        )
        serve(offline, opt.port, not opt.no_browser)
        raise SystemExit

    from preview import sample

    serve(
        Station(opt.storage, demo=sample(opt.recording)), opt.port, not opt.no_browser
    )
