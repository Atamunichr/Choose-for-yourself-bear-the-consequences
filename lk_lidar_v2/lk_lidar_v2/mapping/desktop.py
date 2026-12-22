"""One-click patrol map. Only the Windows PC serves HTTP, on loopback."""
import base64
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
    main()
""" % (FILES,)


def package():
    return json.dumps({name: (ROOT / name).read_text('utf8') for name in FILES}).encode() + b'\n'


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

    def receive(self, pipe):
        try:
            for line in pipe:
                if line.strip() == b'LK_READY':
                    self.ready.set()
                elif line.startswith(b'LK_MAP '):
                    body = zlib.decompress(base64.b64decode(line[7:].strip(), validate=True))
                    if not isinstance(json.loads(body)['frame'], dict):
                        raise ValueError('无效地图')
                    self.body = body
                    self.last = time.monotonic()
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
        while not feed.finished.wait(2):
            proc.stdin.write(b'.')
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


def main():
    ssh = shutil.which('ssh')
    if not ssh:
        raise RuntimeError('需要安装 OpenSSH 客户端')
    payload = package()
    feed = Feed()
    try:
        http = server(feed.snapshot, '127.0.0.1', 8765)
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


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('已关闭巡逻地图。')
    except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
        print(exc, file=sys.stderr)
        sys.exit(1)
