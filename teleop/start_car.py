"""Explicit live launch only. No connection on import or during preview."""
import io
import shlex
import shutil
import subprocess
import tarfile
import threading
import time
import uuid
from pathlib import Path

from station import Station, HERE, serve

FILES = (
    "car_run.py",
    "teleop_web.py",
    "drive_gate.py",
    "mapper.py",
    "archive.py",
    "footprint.py",
    "model.py",
    "lk_mapping.yaml",
    "teleop.html",
    "control.js",
    "motion.js",
    "atlas.js",
    "panel.css",
)


def bundle():
    data = io.BytesIO()
    with tarfile.open(fileobj=data, mode="w:gz") as z:
        for f in FILES:
            z.add(HERE / f, arcname=f)
    return data.getvalue()


def build_command(ssh, host, folder, allow):
    # Send one framed tarball. The rest of stdin is the session heartbeat.
    runner = """import io,sys,tarfile,pathlib,subprocess,time,os
p=pathlib.Path(sys.argv[1]);p.mkdir(mode=0o700);os.chdir(p)
n=int(sys.stdin.buffer.readline())
with tarfile.open(fileobj=io.BytesIO(sys.stdin.buffer.read(n)),mode='r:gz') as z:
    for m in z:
        if not m.isfile() or pathlib.Path(m.name).name!=m.name: raise ValueError('bad file')
        pathlib.Path(m.name).write_bytes(z.extractfile(m).read())
pathlib.Path('lease').touch()
child=subprocess.Popen(['python3','-Bu','car_run.py']+sys.argv[2:],stdin=subprocess.DEVNULL)
try:
    while child.poll() is None and sys.stdin.buffer.readline():
        pathlib.Path('lease').touch()
finally:
    if child.poll() is None:
        child.terminate()
        child.wait(timeout=35)
"""
    inner = (
        "source ~/init_env.sh >/dev/null && exec python3 -Bu -c "
        + shlex.quote(runner)
        + " "
        + folder
    )
    if allow:
        inner += " --drivers"
    return [
        ssh,
        "-T",
        "-o",
        "ExitOnForwardFailure=yes",
        "-o",
        "ConnectTimeout=6",
        "-o",
        "StrictHostKeyChecking=yes",
        "-o",
        "ServerAliveInterval=5",
        "-o",
        "ServerAliveCountMax=3",
        "-L",
        "127.0.0.1:18765:127.0.0.1:18765",
        "-L",
        "127.0.0.1:18766:127.0.0.1:18766",
        host,
        "docker exec -i -u ubuntu MentorPi bash -c " + shlex.quote(inner),
    ]


def main():
    print("实车模式。仅在独占小车、车轮已架空、现场可断电时启动。")
    choice = input("输入 1 仅复用已有驱动，2 允许启动缺少的底盘和雷达，其他输入退出 > ").strip()
    if choice not in ("1", "2"):
        return
    ssh = shutil.which("ssh")
    if not ssh:
        raise SystemExit("请安装 OpenSSH 客户端")
    payload = bundle()
    folder = "/tmp/lk_remote_" + uuid.uuid4().hex
    cmd = build_command(ssh, "pi@192.168.149.1", folder, choice == "2")
    print("正在建立 SSH 隧道，请在本机终端按提示登录。临时目录", folder)
    p = subprocess.Popen(
        cmd,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        bufsize=-1,
        creationflags=getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0),
    )
    done = threading.Event()
    ready = threading.Event()

    def monitor():
        for line in p.stdout:
            if b"LK_DASHBOARD_READY" in line:
                ready.set()
            print(line.decode("utf8", "replace").strip(), flush=True)
        done.set()
        print("SSH 已退出，网页不再转发指令。关闭本窗口前确认车轮已停止。")

    def pulse():
        try:
            while not done.wait(3):
                p.stdin.write(b"ping\n")
                p.stdin.flush()
        except (OSError, ValueError):
            done.set()

    try:
        threading.Thread(target=monitor, daemon=True).start()
        p.stdin.write(str(len(payload)).encode() + b"\n" + payload)
        p.stdin.flush()
        threading.Thread(target=pulse, daemon=True).start()
        while not ready.wait(0.3):
            if done.is_set():
                raise SystemExit("启动失败，请检查 SSH 登录、端口及车端日志")
        station = Station(HERE / "maps" / "sessions", live=True)
        station.disconnected = done
        serve(station)
    finally:
        done.set()
        p.stdin.close()
        try:
            p.wait(timeout=40)
        except subprocess.TimeoutExpired:
            p.terminate()


if __name__ == "__main__":
    main()
