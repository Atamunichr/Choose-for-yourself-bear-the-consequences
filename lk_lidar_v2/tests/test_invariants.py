"""固定种子逐帧对照。参考算法只用二维向量旋转、点积和叉积判方向。"""

import math
import random
import statistics
import unittest
from array import array
from operator import itemgetter

from lk_lidar_v2.core import analyze


SEED = 20261215
DIRS = "front front_left left rear_left rear rear_right right front_right".split()
Q = math.sqrt(0.5)
CENTERS = ((1, 0), (Q, Q), (0, 1), (-Q, Q), (-1, 0), (-Q, -Q), (0, -1), (Q, -Q))


def make_case(index):
    # 每帧独立播种，失败时按 subTest 给出的编号即可单独重放。
    rng = random.Random(SEED + index)
    yaw = rng.choice([-450, -90, 0, 37, 180, 720, rng.uniform(-720, 720)])
    start = rng.uniform(-540, 540)
    n = rng.randint(12, 128)
    step = rng.choice([360 / n, 0.25, rng.uniform(1, 340) / n])
    if index % 5 == 0:
        # 精确命中扇区边界和两侧，覆盖八个方向与 ±180° 接缝。
        n, step = 32, 11.25
        start = 22.5 - yaw + rng.choice([-1e-6, 0, 1e-6])
    if index % 2:
        step = -step
    width = rng.choice([0, 5, 22.5, 90, 180, rng.uniform(0, 180)])
    target = rng.choice([180, -179, start + yaw + width, rng.uniform(-360, 360)])

    low, high = rng.choice([(0.0625, 12), (0.125, 4), (0.5, 32)])
    missing = [math.nan, math.inf, -math.inf, 0.0, -1.0, low / 2, high + 1]
    values = missing + [low, high, low, high]
    values.extend(rng.uniform(low, high) for _ in range(n - len(values)))
    rng.shuffle(values)
    if index % 31 == 0:
        values = [rng.choice(missing) for _ in range(n)]
    elif index % 31 == 1:
        values = [low, high] * (n // 2) + [low] * (n % 2)
    scan = {
        "header": {"stamp": {"sec": 1787050250 + index, "nanosec": 999999999 - index}},
        "angle_min": math.radians(start),
        "angle_increment": math.radians(step),
        "range_min": low, "range_max": high,
        "ranges": array("f", values) if index % 3 == 0 else values,
    }
    if index % 4:
        scan["angle_max"] = math.radians(start + (n - index % 2) * step)
    return scan, yaw, target, width


def reference(scan, yaw, target, width):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    tx, ty = math.cos(math.radians(target)), math.sin(math.radians(target))
    sectors = [[] for _ in CENTERS]
    points, window = [], []
    rejected = dict(non_finite=0, non_positive=0, below_min=0, above_max=0)
    for i, d in enumerate(scan["ranges"]):
        if not math.isfinite(d):
            rejected["non_finite"] += 1
        elif d <= 0:
            rejected["non_positive"] += 1
        elif d < scan["range_min"]:
            rejected["below_min"] += 1
        elif d > scan["range_max"]:
            rejected["above_max"] += 1
        else:
            theta = scan["angle_min"] + i * scan["angle_increment"]
            u, v = math.cos(theta), math.sin(theta)
            x, y = c * u - s * v, s * u + c * v
            # 点积最大即夹角最小。若在分界线上，叉积为正的中心位于逆时针一侧。
            scores = [(round(x * a + y * b, 12), x * b - y * a) for a, b in CENTERS]
            point = (math.degrees(math.atan2(y, x)), d)
            sectors[scores.index(max(scores))].append(point)
            points.append(point)
            delta = math.atan2(x * ty - y * tx, x * tx + y * ty)
            if abs(math.degrees(delta)) <= width + 1e-9:
                window.append(d)
    return sectors, points, window, rejected


class GeometryTests(unittest.TestCase):
    def test_vector_reference(self):
        for index in range(768):
            with self.subTest(index=index):
                scan, yaw, target, width = make_case(index)
                bins, points, window, rejected = reference(scan, yaw, target, width)
                result = analyze(scan, index, yaw_deg=yaw, target_deg=target,
                                 half_width_deg=width)
                closest = [min(group, key=itemgetter(1), default=None) for group in bins]
                stamp = scan["header"]["stamp"]
                self.assertEqual(result.message, {
                    "scan_id": index, "t_ns": stamp["sec"] * 10**9 + stamp["nanosec"],
                    "dirs": DIRS, "valid": list(map(bool, bins)), "n": list(map(len, bins)),
                    "d_m": [round(p[1], 3) if p else None for p in closest],
                })
                self.assertEqual(result.rejected, rejected)
                self.assertEqual(len(result.points) + sum(rejected.values()), len(scan["ranges"]))
                self.assertEqual(result.window_count, len(window))
                if window:
                    self.assertAlmostEqual(result.window_median_m, statistics.median(window), places=12)
                else:
                    self.assertIsNone(result.window_median_m)
                for actual, expected in ((result.nearest, closest), (result.points, points)):
                    for hit, ref in zip(actual, expected, strict=True):
                        if ref is None:
                            self.assertIsNone(hit)
                            continue
                        self.assertEqual(hit[1], ref[1])
                        self.assertTrue(-180 <= hit[0] < 180)
                        self.assertAlmostEqual(math.remainder(hit[0] - ref[0], 360), 0, places=9)
