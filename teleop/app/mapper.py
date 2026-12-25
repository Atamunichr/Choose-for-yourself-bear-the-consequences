"""Vehicle-side read-only sensor adapter and private SLAM process, independent of control."""
import io
import json
import math
import os
import signal
import subprocess
import tempfile
import threading
import time
import zipfile
import zlib
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from archive import encode, uid
from model import Track, Grid, scan_points


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(msg):
    t = msg.header.stamp
    return t.sec + t.nanosec / 1e9


def halt(proc):
    if proc and proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=10)


def main():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node("lk_personal_map")
    buf = Buffer()
    listener = TransformListener(buf, node)
    lock = threading.RLock()
    jobs = threading.Lock()
    tmp = tempfile.TemporaryDirectory(prefix="lk_slam_")
    root = Path(tmp.name)
    times = deque(maxlen=24)
    frame = Track()
    session = uid()
    proc = None
    block = "等待雷达和坐标变换"
    scan = []
    motion = None
    power_time = pose_time = grid_time = 0
    started = time.monotonic()
    scanning = False
    resume_pose = None
    restarting = threading.Event()
    serial = None
    try:
        from slam_toolbox.srv import SerializePoseGraph

        serial = node.create_client(
            SerializePoseGraph, "/lk_map/slam_toolbox/serialize_map"
        )
    except ImportError:
        block = "缺少 slam_toolbox，仅显示雷达"

    def laser(m):
        nonlocal scan, scanning
        try:
            tr = buf.lookup_transform(
                "base_footprint", m.header.frame_id, Time()
            ).transform
            offset = (tr.translation.x, tr.translation.y, yaw(tr.rotation))
            # Odometry often trails the scan. SLAM's message filter handles exact alignment.
            odom_tf = buf.lookup_transform("odom", "base_footprint", Time())
            scanning = (
                abs(
                    Time.from_msg(odom_tf.header.stamp).nanoseconds
                    - Time.from_msg(m.header.stamp).nanoseconds
                )
                < 500_000_000
            )
        except TransformException:
            offset = (0, 0, 0)
            scanning = False
        scan = scan_points(
            m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, offset
        )
        times.append(time.monotonic())
        with lock:
            if scanning and frame.prev and time.monotonic() - pose_time < 0.65:
                frame.match(scan, frame.prev[1:4])

    def odom(m):
        nonlocal motion, power_time
        v = m.twist.twist
        motion = [math.hypot(v.linear.x, v.linear.y), v.angular.z]
        power_time = time.monotonic()

    def valid():
        return proc is not None and proc.poll() is None and not restarting.is_set()

    def grid(m):
        nonlocal grid_time
        if not valid() or m.header.frame_id != "lk_map" or not scanning:
            return
        i = m.info
        if not i.width * i.height or len(m.data) != i.width * i.height:
            return
        g = Grid(
            i.width,
            i.height,
            i.resolution,
            i.origin.position.x,
            i.origin.position.y,
            yaw(i.origin.orientation),
        )
        cells = bytes(m.data).translate(
            bytes(2 if x == 0 else 1 if x == 100 else 0 for x in range(256))
        )
        with lock:
            if resume_pose is None and not frame.bad_matches:
                frame.update(g, cells)
                grid_time = time.monotonic()

    def pose(m):
        nonlocal pose_time, resume_pose
        if not valid() or m.header.frame_id != "lk_map" or not scanning:
            return
        q = m.pose.pose
        xyz = q.position.x, q.position.y, yaw(q.orientation)
        with lock:
            if resume_pose is not None:
                if (
                    math.dist(xyz[:2], resume_pose[:2]) > 0.5
                    or abs(math.remainder(xyz[2] - resume_pose[2], math.tau)) > 0.5
                ):
                    frame.problem = "重定位偏差过大，请重新选择起始位置"
                    return
                resume_pose = None
            if not frame.bad_matches:
                frame.point(stamp(m), *xyz, session)
                pose_time = time.monotonic()

    node.create_subscription(LaserScan, "/scan_raw", laser, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odom_raw", odom, qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped, "/lk_map/pose", pose, 10)
    node.create_subscription(
        OccupancyGrid,
        "/lk_map/grid",
        grid,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )

    def restart(payload=None):
        with jobs:
            restarting.set()
            try:
                return replace_process(payload)
            finally:
                restarting.clear()

    def replace_process(payload=None):
        nonlocal proc, frame, session, block, pose_time, grid_time, resume_pose, started
        if payload and payload.get("finish"):
            halt(proc)
            proc = None
            started = math.inf
            with lock:
                block = "已结束建图 · 可重新新建地图"
                frame = Track()
                session = uid()
                grid_time = pose_time = 0
                resume_pose = None
            return session
        if serial is None:
            raise ValueError("未安装 slam_toolbox")
        with lock:
            new = Track()
            initial = None
            extra = []
            if payload:
                import base64

                state = payload["frame"]
                initial = list(map(float, payload["pose"]))
                if len(initial) != 3 or not all(map(math.isfinite, initial)):
                    raise ValueError("起始位姿无效")
                new.restore(state)
                with zipfile.ZipFile(
                    io.BytesIO(base64.b64decode(payload["graph"]))
                ) as z:
                    for ext in ("posegraph", "data"):
                        (root / ("restore." + ext)).write_bytes(z.read("map." + ext))
                extra = [
                    "-p",
                    "map_file_name:=" + str(root / "restore"),
                    "-p",
                    "map_start_pose:=" + json.dumps(initial),
                ]
            halt(proc)
            proc = None
            for _ in range(15):
                if not node.count_publishers(
                    "/lk_map/grid"
                ) and not node.count_publishers("/lk_map/pose"):
                    break
                time.sleep(0.1)
            else:
                block = "检测到已有建图节点，拒绝重复启动"
                raise ValueError(block)
            with lock:
                frame = new
                session = uid()
                resume_pose = initial
                grid_time = pose_time = 0
                block = "等待定位与栅格"
            proc = subprocess.Popen(
                [
                    "ros2",
                    "run",
                    "slam_toolbox",
                    "async_slam_toolbox_node",
                    "--ros-args",
                    "-r",
                    "__ns:=/lk_map",
                    "-r",
                    "__node:=slam_toolbox",
                    "--params-file",
                    str(Path(__file__).with_name("lk_mapping.yaml")),
                    *extra,
                ],
                start_new_session=True,
            )
            return session

    def graph(expected):
        with jobs:
            if (
                not serial
                or not serial.service_is_ready()
                or expected != session
                or frame.problem
                or resume_pose is not None
            ):
                raise ValueError("当前位姿图不可存档")
            with tempfile.TemporaryDirectory(dir=root) as folder:
                req = SerializePoseGraph.Request()
                req.filename = str(Path(folder) / "map")
                done = threading.Event()
                future = serial.call_async(req)
                future.add_done_callback(lambda f: done.set())
                if not done.wait(25) or future.result().result != 0:
                    raise ValueError("位姿图序列化失败或超时")
                out = io.BytesIO()
                with zipfile.ZipFile(
                    out, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=2
                ) as z:
                    for ext in (".posegraph", ".data"):
                        if not Path(req.filename + ext).stat().st_size:
                            raise ValueError("位姿图文件为空")
                        z.write(req.filename + ext, "map" + ext)
                return out.getvalue()

    def state():
        now = time.monotonic()
        alive = len(times) > 1 and now - times[-1] < 1
        hz = (len(times) - 1) / max(0.001, times[-1] - times[0]) if alive else None
        with lock:
            data = frame.frame()
            note = block
            if proc is not None and proc.poll() is not None:
                note = "建图进程已退出，仅显示雷达"
            elif resume_pose is not None:
                note = "正在按指定位置重定位"
            elif not alive:
                note = "雷达数据中断"
            elif not scanning:
                note = "TF 尚未就绪，点云以雷达为原点"
            elif grid_time and pose_time:
                note = "" if now - pose_time < 2 else "定位更新暂停，保留最后车姿"
            data.update(
                session=session,
                kind="live",
                scan=scan if alive else [],
                hz=hz,
                motion=motion if now - power_time < 1 else None,
                note=note,
                located=bool(
                    scanning
                    and alive
                    and pose_time
                    and now - pose_time < 2
                    and not frame.problem
                ),
                ready=bool(
                    valid()
                    and scanning
                    and alive
                    and grid_time
                    and pose_time
                    and not frame.problem
                    and resume_pose is None
                ),
            )
            return data

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def answer(self, raw, code=200):
            self.send_response(code)
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/frame":
                self.answer(zlib.compress(encode(state()), 1))
            else:
                self.send_error(404)

        def do_POST(self):
            if self.headers.get("X-LK-Bridge") != "station" or self.headers.get(
                "Origin"
            ):
                self.send_error(403)
                return
            try:
                obj = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if self.path == "/graph":
                    data = graph(obj["session"])
                elif self.path == "/restart":
                    data = encode(dict(session=restart(obj or None)))
                else:
                    raise ValueError("无效操作")
            except Exception as exc:
                self.answer(encode(dict(error=str(exc))), 409)
                return
            self.answer(data)

    http = ThreadingHTTPServer(("127.0.0.1", 18766), Handler)
    threading.Thread(target=http.serve_forever, daemon=True).start()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if (
                serial
                and proc is None
                and scanning
                and time.monotonic() - started > 2
                and not jobs.locked()
            ):
                started = time.monotonic() + 30
                try:
                    restart()
                except Exception as exc:
                    block = str(exc)
    except KeyboardInterrupt:
        pass
    finally:
        http.shutdown()
        halt(proc)
        tmp.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
