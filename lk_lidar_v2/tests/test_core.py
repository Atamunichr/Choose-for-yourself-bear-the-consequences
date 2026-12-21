"""仅依赖标准库。实测回归直接读取相邻的 S01_lidar 和统一合同。"""

import json
import math
import runpy
import unittest
from array import array
from pathlib import Path

from lk_lidar_v2.core import DIRS, analyze


ROOT = Path(__file__).resolve().parents[2]
SAMPLES = ROOT / "S01_lidar"
CONTRACT = ROOT / "patrol_interfaces" / "contract.py"


def frame(values=(1.0,), start=0, step=1):
    return {
        "header": {"stamp": {"sec": 1_787_050_250, "nanosec": 515_701_913}},
        "angle_min": math.radians(start),
        "angle_increment": math.radians(step),
        "range_min": 0.05, "range_max": 12.0, "ranges": values,
    }


def read_sample(name):
    # 只认两份样本的行结构，独立于产品的输入解析器。
    lines = (SAMPLES / name).read_text(encoding="utf-8-sig").splitlines()
    fields = dict(s.strip().split(": ", 1) for s in lines if ": " in s)
    values = lines[lines.index("ranges:") + 1:lines.index("intensities:")]
    scan = {key: float(fields[key]) for key in (
        "angle_min", "angle_max", "angle_increment", "range_min", "range_max",
        "time_increment", "scan_time")}
    scan["header"] = {"stamp": {k: int(fields[k]) for k in ("sec", "nanosec")}}
    scan["ranges"] = [float(s.removeprefix("- ").replace(".nan", "nan")) for s in values]
    return scan


class CoreTests(unittest.TestCase):
    def assert_counts(self, result, total):
        self.assertEqual(len(result.points), sum(result.message["n"]))
        self.assertEqual(total, len(result.points) + sum(result.rejected.values()))
        self.assertTrue(all(-180 <= a < 180 and d > 0 for a, d in result.points))
        self.assertEqual(result.message["valid"], [p is not None for p in result.nearest])
        json.dumps(result.message, allow_nan=False)

    @unittest.skipUnless(SAMPLES.is_dir() and CONTRACT.is_file(), "独立部署目录未带 S01 和合同")
    def test_real_scans_match_every_field_and_contract(self):
        check = runpy.run_path(str(CONTRACT))["check"]
        records = (SAMPLES / "sectors_real.jsonl").read_text(encoding="utf-8-sig")
        expected = [json.loads(line) for line in records.splitlines() if line.strip()]
        self.assertEqual(len(expected), 2)
        cases = [("front_near.txt", 11, 0.587, 0, -8.31, 414),
                 ("front_far.txt", 9, 0.902, 1, 49.34, 411)]
        for i, (file, count, median, sector, angle, valid) in enumerate(cases):
            with self.subTest(file=file):
                result = analyze(read_sample(file), i + 1)
                self.assertEqual(result.message, expected[i])
                check("sectors", result.message)
                self.assert_counts(result, 447)
                self.assertEqual(len(result.points), valid)
                self.assertEqual(result.window_count, count)
                self.assertAlmostEqual(result.window_median_m, median, places=6)
                self.assertAlmostEqual(result.nearest[sector][0], angle, places=2)

    def test_boundaries_are_inclusive_on_the_left_after_rotation(self):
        for offset, shift in [(-1e-7, -1), (0, 0), (1e-7, 0)]:
            with self.subTest(offset=offset):
                # 从负角开始，转到 -22.5°，依次命中八个扇区的左边界。
                scan = frame(range(1, 9), -112.5 + offset, 45)
                result = analyze(scan, 0, yaw_deg=450)
                self.assertEqual(result.message["n"], [1] * 8)
                self.assertEqual(result.message["d_m"], [(i - shift) % 8 + 1 for i in range(8)])
                self.assert_counts(result, 8)

    def test_clockwise_scan_with_wrapped_window_and_optional_end(self):
        scan = frame(array("f", [4, 3, 2, 1]), 186, -4)
        for end in (174, 170):
            result = analyze(dict(scan, angle_max=math.radians(end)), 1,
                             target_deg=-180, half_width_deg=2)
            self.assertEqual(result.window_count, 2)
            self.assertEqual(result.window_median_m, 2.5)
            self.assertEqual(result.message["d_m"][4], 1)
            self.assertEqual([round(a) for a, d in result.points], [-174, -178, 178, 174])
            self.assert_counts(result, 4)

    def test_missing_data_and_inclusive_limits(self):
        bad = [0, -1, math.nan, math.inf, -math.inf, 0.04999, 12.00001]
        empty = analyze(frame(bad), 0)
        self.assertEqual(empty.rejected, dict(non_positive=2, non_finite=3, below_min=1, above_max=1))
        self.assertEqual(empty.message["d_m"], [None] * 8)
        self.assertEqual(empty.message["valid"], [False] * 8)
        self.assertEqual(empty.message["n"], [0] * 8)
        self.assertEqual(empty.window_count, 0)
        self.assertIsNone(empty.window_median_m)
        self.assert_counts(empty, len(bad))
        result = analyze(frame(bad + [0.05, 12]), 0)
        self.assertEqual([d for _, d in result.points], [0.05, 12])
        self.assert_counts(result, len(bad) + 2)

    def test_obstacle_is_preserved_before_rounding(self):
        scan = frame([1.0, 0.0514, 0.0512, 1.0, 1.0], -2)
        scan["intensities"] = [0] * 5
        result = analyze(scan, 0)
        self.assertEqual(result.nearest[0], (0, 0.0512))
        self.assertEqual(result.message["d_m"][0], 0.051)
        self.assertEqual(result.window_median_m, 1)
        self.assertEqual(result.message["t_ns"], 1_787_050_250_515_701_913)
        self.assertEqual(result.message["dirs"], list(DIRS))
        tiny = analyze(dict(frame([0.0001]), range_min=0), 1, half_width_deg=0)
        self.assertEqual(tiny.message["d_m"][0], 0.0001)
        self.assertEqual(tiny.window_count, 1)

    def test_invalid_structure_and_metadata(self):
        for key in frame():
            scan = frame()
            del scan[key]
            with self.subTest(missing=key), self.assertRaises(ValueError):
                analyze(scan, 1)
        for key, values in {
            "header": [None, {}, {"stamp": []}],
            "ranges": [None, [], "12", b"12", [None], [True], ["1.0"], {}],
            "angle_increment": [0, math.nan, math.inf, True],
            "angle_min": [None, math.inf, 1e308, 10**400],
            "angle_max": [-1, 1, math.nan],
            "range_min": [-0.1, 12, math.nan],
            "range_max": [0.04, math.inf],
            "scan_time": [-1], "time_increment": [math.nan],
        }.items():
            for value in values:
                with self.subTest(field=key, value=value), self.assertRaises(ValueError):
                    analyze({**frame(), key: value}, 1)
        with self.assertRaises(ValueError):
            analyze(None, 0)

    def test_invalid_timestamp_and_arguments(self):
        for sec, ns in [(0, 0), (-1, 9), (1, -1), (1, 10**9), (1.0, 1), (True, 1), (1, False)]:
            scan = frame()
            scan["header"]["stamp"] = {"sec": sec, "nanosec": ns}
            with self.subTest(sec=sec, ns=ns), self.assertRaises(ValueError):
                analyze(scan, 0)
        for scan_id in [-1, 1.0, True, None]:
            with self.subTest(scan_id=scan_id), self.assertRaises(ValueError):
                analyze(frame(), scan_id)
        for options in [dict(yaw_deg=math.inf), dict(target_deg=True),
                        dict(half_width_deg=-1), dict(half_width_deg=181)]:
            with self.subTest(options=options), self.assertRaises(ValueError):
                analyze(frame(), 0, **options)


if __name__ == "__main__":
    unittest.main()
