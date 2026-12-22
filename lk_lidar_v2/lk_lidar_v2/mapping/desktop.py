"""One-click patrol map. Only the Windows PC serves HTTP, on loopback."""
import argparse
import base64
import hashlib
import math
import queue
import json
import shlex
import shutil
import subprocess
import sys
import threading
import time
import webbrowser
import zlib
from pathlib import Path

from .archive import Library, Recorder, last_pose
from .live import server

ROOT = Path(__file__).resolve().parents[2]
FILES = (
    'config/lk_mapping.yaml',
    'lk_lidar_v2/__init__.py', 'lk_lidar_v2/records.py',
    'lk_lidar_v2/mapping/__init__.py', 'lk_lidar_v2/mapping/coverage.py',
    'lk_lidar_v2/mapping/live.py', 'lk_lidar_v2/mapping/replay.py',
    'lk_lidar_v2/mapping/vehicle.py',
)
# The first line carries only the listed sources. Later bytes are lease heartbeats.
BOOT = """import json,sys,pathlib,tempfile,os
files=json.loads(sys.stdin.buffer.readline())
with tempfile.TemporaryDirectory(prefix='lk_patrol_map_') as folder:
    os.chdir(folder)
    sys.path.insert(0,folder)
    for name in %r:
        p=pathlib.Path(name)
        p.parent.mkdir(exist_ok=True,parents=True)
        p.write_text(files[name],encoding='utf8')
    from lk_lidar_v2.mapping.vehicle import main
    main(files.get('restore'))
""" % (FILES,)


def package(restore=None):
    data = {name: (ROOT / name).read_text('utf8') for name in FILES}
    if restore:
        data['restore'] = restore
    return json.dumps(data).encode() + b'\n'


def restore_input(library):
    key = int(input('请输入地图库中标为「可续建」的版本编号，其他输入退出 > '))
    files = library.graph(key)
    x, y, angle = last_pose(library.get(key))
    print(f'上次结束位置仅供参考：{x:.3f}, {y:.3f}, {math.degrees(angle):.2f}')
    pos = input('确认同一场地、小车停稳。填写当前 X、Y（米）和朝向（度），逗号分隔 > ')
    x, y, angle = map(float, pos.replace('，', ',').split(','))
    if not all(map(math.isfinite, (x, y, angle))):
        raise ValueError('无效坐标')
    if input('将连接小车并另开场次，不沿用旧覆盖率。输入 YES 确认 > ').strip() != 'YES':
        raise ValueError('已取消续建')
    restore = {ext: base64.b64encode(zlib.compress(raw, 2)).decode() for ext, raw in files.items()}
    restore['pose'] = [x, y, math.radians(angle)]
    return key, restore


def command(ssh):
    inner = ('source ~/init_env.sh >&2 && export RCUTILS_LOGGING_USE_STDOUT=0 && '
             'exec python3 -Bu -c ' + shlex.quote(BOOT))
    return [ssh, '-T', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=8',
            '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=3',
            'pi@192.168.149.1', 'docker exec -i -u ubuntu MentorPi bash -c ' + shlex.quote(inner)]


class Feed:
    def __init__(self):
        self.body = b'null'
        self.ready = threading.Event()
        self.finished = threading.Event()
        self.last = None
        self.recorder = None
        self.key = None
        self.parts = {}
        self.verified = set()

    def graph_line(self, line):
        tag, key, *fields = line.split()
        key = int(key)
        if not self.recorder or key != self.recorder.pending:
            return
        if key != self.key:
            self.parts = {}
            self.verified = set()
            self.key = key
        try:
            if tag == b'LK_DONE' and self.verified == {'posegraph', 'data'}:
                self.recorder.finish(key, self.parts)
            elif tag in (b'LK_PART', b'LK_SUM'):
                ext = fields[0].decode()
                if ext not in ('posegraph', 'data') or ext in self.verified:
                    raise ValueError('文件次序错误')
                target = self.parts.setdefault(ext, bytearray())
                if tag == b'LK_PART':
                    target.extend(zlib.decompress(base64.b64decode(fields[1], validate=True)))
                elif hashlib.sha256(target).hexdigest() == fields[1].decode():
                    self.verified.add(ext)
                else:
                    raise ValueError('续建文件校验失败')
                return
            else:
                self.recorder.finish(key, None)
        except Exception as exc:
            self.recorder.finish(key, None, str(exc))
        self.parts = {}


    def receive(self, pipe):
        try:
            for line in pipe:
                if line.strip() == b'LK_READY':
                    self.ready.set()
                elif line.startswith(b'LK_MAP '):
                    body = zlib.decompress(base64.b64decode(line[7:].strip(), validate=True))
                    data = json.loads(body)
                    if not isinstance(data['frame'], dict):
                        raise ValueError('无效地图')
                    self.body = body
                    self.last = time.monotonic()
                    if self.recorder:
                        self.recorder.observe(data)
                elif line.startswith((b'LK_PART ', b'LK_SUM ', b'LK_DONE ', b'LK_FAIL ')):
                    self.graph_line(line)
                else:
                    print(line.decode('utf8', 'replace').strip())
        finally:
            self.finished.set()

    def snapshot(self):
        if self.last is not None and time.monotonic() - self.last > 5:
            raise TimeoutError('地图快照已中断')
        return self.body


def upload(proc, feed, payload):
    try:
        proc.stdin.write(payload)
        proc.stdin.flush()
        while not feed.finished.wait(.5):
            msg = b'.\n'
            if feed.recorder:
                try:
                    key, segment = feed.recorder.requests.get_nowait()
                    if key == feed.recorder.pending:
                        msg = f'G {key} {segment}\n'.encode()
                except queue.Empty:
                    pass
            proc.stdin.write(msg)
            proc.stdin.flush()
    except (OSError, ValueError):
        feed.finished.set()


def session(proc, feed, payload, url):
    sender = threading.Thread(target=upload, args=(proc, feed, payload), daemon=True)
    reader = threading.Thread(target=feed.receive, args=(proc.stdout,), daemon=True)
    try:
        reader.start()
        sender.start()
        deadline = time.monotonic() + 90
        opened = False
        while not feed.finished.wait(.2):
            if not opened and feed.ready.is_set():
                opened = True
                print('已启动只读展示，等待定位与地图。浏览器地址', url)
                webbrowser.open(url)
            if not opened and time.monotonic() > deadline:
                raise RuntimeError('连接超时，请检查 SSH 登录和车端环境')
        raise RuntimeError('连接已结束，请检查上方登录、雷达、总控和建图日志。')
    finally:
        feed.finished.set()
        sender.join(timeout=1)
        if sender.is_alive():
            proc.terminate()
        else:
            try:
                proc.stdin.close()
            except OSError:
                pass
        try:
            proc.wait(timeout=18 if feed.ready.is_set() else 3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)
        reader.join(timeout=2)
        proc.stdout.close()


def history(root):
    archive = Recorder(Library(root), offline=True)
    http = server(lambda: b'null', '127.0.0.1', 8766, archive)
    try:
        print('离线巡逻地图库 http://127.0.0.1:8766/  按 Ctrl+C 关闭')
        webbrowser.open('http://127.0.0.1:8766/')
        http.serve_forever()
    finally:
        http.server_close()


def main(history_only=False, resume=False):
    root = ROOT / 'maps'
    if history_only:
        return history(root)
    ssh = shutil.which('ssh')
    if not ssh:
        raise RuntimeError('需要安装 OpenSSH 客户端')
    lib = Library(root)
    parent, restore = restore_input(lib) if resume else (None, None)
    payload = package(restore)
    feed = Feed()
    feed.recorder = Recorder(lib, parent=parent)
    try:
        http = server(feed.snapshot, '127.0.0.1', 8765, feed.recorder)
    except OSError as exc:
        raise RuntimeError('本机 8765 端口不可用，请检查是否已经开启巡逻地图') from exc
    threading.Thread(target=http.serve_forever, daemon=True).start()
    try:
        print('正在连接 MentorPi，只启动巡逻建图和网页。请按终端提示登录，按 Ctrl+C 退出。')
        proc = subprocess.Popen(command(ssh), stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                creationflags=getattr(subprocess, 'CREATE_NEW_PROCESS_GROUP', 0))
        session(proc, feed, payload, 'http://127.0.0.1:8765/')
    finally:
        http.shutdown()
        http.server_close()
        feed.recorder.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--history', action='store_true')
    modes.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    try:
        main(args.history, args.resume)
    except KeyboardInterrupt:
        print('已关闭巡逻地图。')
    except (OSError, RuntimeError, ValueError, EOFError, subprocess.SubprocessError) as exc:
        print(exc, file=sys.stderr)
        sys.exit(1)
