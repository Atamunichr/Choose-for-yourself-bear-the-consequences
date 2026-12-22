"""Load an existing format-2 recording locally. No ROS or network imports."""
import bisect
import csv
import io
import json
import math
import zipfile
from pathlib import Path
from footprint import ray
from model import Track, Grid, scan_points


def sample(recording):
    if not recording:
        recording = next(
            (
                f
                for f in [
                    Path.cwd() / "records.zip",
                    Path(__file__).resolve().parents[2] / "records.zip",
                    Path("D:/Learning/嵌入式/records.zip"),
                ]
                if f.is_file()
            ),
            None,
        )
    track = Track()
    if recording:
        with zipfile.ZipFile(recording) as z:
            roots = sorted(n[:-9] for n in z.namelist() if n.endswith("/radar.csv"))

            def rows(file):
                name = roots[-1] + file + ".csv"
                if z.getinfo(name).file_size > 64 * 1024 * 1024:
                    raise ValueError("单个 CSV 超过 64 MiB")
                text = z.read(name).decode("utf-8-sig").replace("\r", "")
                return list(csv.DictReader(io.StringIO(text)))

            states = {}
            for r in rows("status"):
                states.setdefault(r["scan_id"], r)
            poses = [
                tuple(float(r[k]) for k in ("time_s", "x_m", "y_m", "yaw_rad"))
                for r in rows("trajectory")
            ]
            scans = rows("radar")
        times = [p[0] for p in poses]
        for t, x, y, a in poses:
            track.point(t, x, y, a)

        def beams():
            for s in scans:
                state = states.get(s["scan_id"])
                if not state or not state["data_age_s"]:
                    continue
                age = float(state["data_age_s"])
                t = float(state["time_s"]) - age
                j = bisect.bisect_right(times, t)
                if (
                    not 0 <= age <= 0.5
                    or not 0 < j < len(times)
                    or times[j] - times[j - 1] > 0.5
                ):
                    continue
                a, b = poses[j - 1], poses[j]
                f = (t - a[0]) / (b[0] - a[0])
                pose = (
                    a[1] + f * (b[1] - a[1]),
                    a[2] + f * (b[2] - a[2]),
                    a[3] + f * math.remainder(b[3] - a[3], math.tau),
                )
                yield pose, scan_points(
                    [r or 0 for r in json.loads(s["bins_72"])],
                    0,
                    math.tau / 72,
                    0.05,
                    12,
                )

        stream = beams()
        note = "历史行驶记录 · 72 格近似投影 · 全程轨迹"
    else:
        file = Path(__file__).resolve().parent.parent / "front_far.txt"
        if not file.exists():
            return dict(kind="demo", note="未找到本地样例")
        head, raw = file.read_text("utf8").split("ranges:", 1)
        params = dict(line.split(": ", 1) for line in head.splitlines() if ": " in line)
        ranges = [
            float(line[2:])
            for line in raw.split("intensities:")[0].splitlines()
            if line.startswith("- ")
        ]
        track.point(0, 0, 0, 0)
        poses = track.path
        stream = [
            (
                (0, 0, 0),
                scan_points(
                    ranges,
                    float(params["angle_min"]),
                    float(params["angle_increment"]),
                    0.05,
                    12,
                ),
            )
        ]
        note = "单帧雷达样例 · 无 SLAM 定位"
    xs, ys = zip(*(p[1:3] for p in poses))
    g = Grid(
        math.ceil((max(xs) - min(xs) + 26) * 20),
        math.ceil((max(ys) - min(ys) + 26) * 20),
        0.05,
        min(xs) - 13,
        min(ys) - 13,
    )
    if g.w * g.h > 4000000:
        raise ValueError("异常地图尺寸")
    scores = [0] * (g.w * g.h)
    pts = []
    for pose, pts in stream:
        x, y, h = g.local(*pose)
        c, s = math.cos(h), math.sin(h)
        for dx, dy in pts:
            u, v = int(x + (c * dx - s * dy) / g.r), int(y + (s * dx + c * dy) / g.r)
            for i, j in ray(int(x), int(y), u, v):
                k = j * g.w + i
                scores[k] = max(-10, scores[k] - 1)
            scores[v * g.w + u] = min(10, scores[v * g.w + u] + 3)
    track.update(g, bytes(1 if v >= 3 else 2 if v < 0 else 0 for v in scores))
    return dict(**track.frame(), kind="demo", scan=pts, note=note, located=True)
