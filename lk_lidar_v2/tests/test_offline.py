import json
import tempfile
import unittest
from pathlib import Path

from lk_lidar_v2.calibration import alignment, window_stats
from lk_lidar_v2.offline import convert

SAMPLES = Path(__file__).resolve().parents[2] / "S01_lidar"
RAW = """header:
  stamp: {sec: 1700000000, nanosec: 42}
  frame_id: lidar_frame
angle_min: 0
angle_increment: 0.1
range_min: 0.05
range_max: 12
ranges: [0.3, .nan, .inf, 12.1, 0]
---
"""


class CalibrationTests(unittest.TestCase):
    def test_yaw_wrap_and_inconsistent(self):
        pairs = [(0, 181), (90, -91), (180, 0), (-90, 90)]
        self.assertEqual(alignment(pairs)["yaw_deg"], -180)
        self.assertIsNone(alignment([(0, 0), (90, -90), (180, 180)])["yaw_deg"])
        self.assertEqual(alignment([(0, -7), (90, 83), (-90, -97)])["yaw_deg"], 7)
        with self.assertRaises(ValueError):
            alignment([(0, 0), (360, 1), (20, 20)])

    def test_coverage_and_true_errors(self):
        s = window_stats([.5, .6, None, .7], .6)
        self.assertAlmostEqual(s["mae_m"], .2 / 3)
        self.assertEqual(s["abs_bias_m"], 0)
        self.assertEqual(s["coverage"], .75)
        self.assertIsNone(window_stats([None], .5)["median_m"])
        self.assertIsNone(window_stats([.6])["std_m"])
        with self.assertRaises(ValueError):
            window_stats([1.], float("nan"))


class ExportTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.out = self.root / "trial"
        self.src = self.root / "capture.txt"
        self.src.write_text(RAW, encoding="utf-8-sig")

    @unittest.skipUnless(SAMPLES.is_dir(), "requires team samples")
    def test_full_recordings_and_report(self):
        summary = convert([SAMPLES/"front_near.txt", SAMPLES/"front_far.txt"], self.out,
                          expect=SAMPLES/"sectors_real.jsonl")
        self.assertTrue(summary["reference_matched"])
        self.assertEqual([round(x["median_m"], 3) for x in summary["recordings"]], [.587, .902])
        diag = self.out / "diagnostics.jsonl"
        records = list(map(json.loads, diag.read_text("utf8").splitlines()))
        self.assertEqual([x["window_n"] for x in records], [11, 9])
        self.assertEqual([sum(x["rejected"].values()) for x in records], [33, 36])
        self.assertIn('"t_ns":"1787050250515701912"', (self.out/"viewer.html").read_text("utf8"))

    def test_multi_frame_and_no_overwrite(self):
        self.src.write_text(RAW + RAW.replace("42", "43"), encoding="utf-8-sig")
        s = convert([self.src], self.out, preview_limit=1, truth=.3)
        self.assertEqual((s["frames"], s["preview_frames"]), (2, 1))
        records = list(map(json.loads, (self.out/"sectors.jsonl").read_text("utf8").splitlines()))
        self.assertEqual(records[1]["t_ns"] - records[0]["t_ns"], 1)
        with self.assertRaises(FileExistsError):
            convert([self.src], self.out)

    def test_unsafe_text_never_becomes_html(self):
        self.src.write_text(RAW.replace("lidar_frame", "'</script><script>bad()'"), encoding="utf8")
        convert([self.src], self.out)
        self.assertNotIn("</script><script>bad()", (self.out/"viewer.html").read_text("utf8"))

    def test_failure_does_not_leave_partial_export(self):
        for bad in (RAW, "ranges: [", "42", "header: {}\nheader: {}\n",
                    RAW.replace("0.3", "'... truncated'")):
            with self.subTest(bad=bad):
                self.src.write_text(RAW + bad, encoding="utf8")
                with self.assertRaisesRegex(ValueError, "frame 2"):
                    convert([self.src], self.out)
                self.assertFalse(self.out.exists())

    def test_failed_reference_and_headless_mode(self):
        dest = self.root/"base"
        convert([self.src], dest, preview_limit=0)
        self.assertFalse((dest/"viewer.html").exists())
        expect = dest/"sectors.jsonl"
        original = expect.read_text("utf8")
        for wrong in ["", original * 2, original.replace("true", "1")]:
            expect.write_text(wrong, encoding="utf8")
            with self.assertRaises(ValueError):
                convert([self.src], self.out, expect=expect)
            self.assertFalse(self.out.exists())
