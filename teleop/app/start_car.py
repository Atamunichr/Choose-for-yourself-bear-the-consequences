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

from station import HERE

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


def run(allow, cancel, on_ready):
    if cancel.is_set():
        return
    ssh = shutil.which("ssh")
    if not ssh:
        raise RuntimeError("请安装 OpenSSH 客户端")
    payload = bundle()
    folder = "/tmp/lk_remote_" + uuid.uuid4().hex
    cmd = build_command(ssh, "pi@192.168.149.1", folder, allow)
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
        deadline = time.monotonic() + 90
        while not ready.wait(0.2):
            if cancel.is_set():
                return
            if done.is_set():
                raise RuntimeError("连接失败，请查看启动窗口的 SSH 和驱动日志")
            if time.monotonic() > deadline:
                raise RuntimeError("连接超时，请检查网络和登录提示")
        on_ready(done)
    finally:
        done.set()
        try:
            p.stdin.close()
        except OSError:
            pass
        try:
            p.wait(timeout=40 if ready.is_set() else 2)
        except subprocess.TimeoutExpired:
            p.terminate()
            p.wait(timeout=5)
