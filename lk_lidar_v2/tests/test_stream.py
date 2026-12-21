"""Exercise the ROS-independent gate with independent acquisition and receipt clocks."""
import json
import math
import unittest
from array import array
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from lk_lidar_v2.node import LIVE, REPLAY, as_scan, check_topics
from lk_lidar_v2.stream import ScanStream


SECOND = 1_000_000_000
STAMP = 1_787_050_250_515_701_912
SAMPLES = Path(__file__).resolve().parents[2] / "S01_lidar"


def frame(stamp=STAMP, samples=(1.25,)):
    sec, ns = divmod(stamp, SECOND)
    return as_scan(SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=ns), frame_id="lidar"),
        angle_min=0.0, angle_max=(len(samples) - 1) * math.pi / 4,
        angle_increment=math.pi / 4, time_increment=0.001, scan_time=0.1,
        range_min=0.05, range_max=12.0, ranges=array("f", samples),
    ))


class StreamTests(unittest.TestCase):
    def setUp(self):
        self.wall = STAMP
        self.steady = 0
        self.out = []
        self.logs = []
        self.stream = self.make_stream()

    def make_stream(self, **params):
        return ScanStream(self.out.append, lambda level, text: self.logs.append(text),
                          wall_ns=lambda: self.wall, steady_ns=lambda: self.steady, **params)

    @unittest.skipUnless(SAMPLES.is_dir(), "未附 S01_lidar 采样目录")
    def test_reference_captures_in_replay(self):
        import yaml

        expected = (SAMPLES / "sectors_real.jsonl").read_text(encoding="utf-8-sig")
        stream = self.make_stream(replay=True)
        for name in ("front_near.txt", "front_far.txt"):
            with (SAMPLES / name).open(encoding="utf-8-sig") as source:
                scan = next(yaml.safe_load_all(source))
            self.assertTrue(stream.receive(scan))
        self.assertEqual([json.loads(s) for s in self.out],
                         [json.loads(s) for s in expected.splitlines() if s.strip()])

    def test_strict_json_partial_scan_and_yaw(self):
        stream = self.make_stream(yaw_deg=90.0)
        self.assertTrue(stream.receive(frame(samples=[0.125, math.inf, math.nan])))
        self.assertEqual(len(self.out), 1)
        msg = json.loads(self.out[0], parse_constant=self.fail)
        self.assertEqual(set(msg), {"scan_id", "t_ns", "dirs", "d_m", "n", "valid"})
        self.assertEqual(msg["t_ns"], STAMP)
        self.assertEqual(msg["d_m"], [None, None, 0.125] + [None] * 5)
        self.assertEqual(msg["n"], [0, 0, 1] + [0] * 5)
        self.assertEqual(msg["valid"], [False, False, True] + [False] * 5)

    def test_rejections_do_not_poison_order_or_consume_ids(self):
        receive = self.stream.receive
        self.assertFalse(receive(frame(STAMP - SECOND - 1)))
        self.assertTrue(receive(frame(STAMP - SECOND)))
        self.assertTrue(receive(frame()))
        self.assertFalse(receive(frame()))
        self.assertFalse(receive(frame(STAMP - 1)))
        self.assertFalse(receive(frame(STAMP + SECOND + 1)))
        self.assertFalse(receive(frame(STAMP + SECOND, [])))
        self.assertTrue(receive(frame(STAMP + SECOND)))
        self.assertEqual([json.loads(s)["scan_id"] for s in self.out], [1, 2, 3])
        self.assertEqual(self.stream.rejects,
                         dict(duplicate=1, backwards=1, invalid=1, stale=1, future=1))

    def test_replay_only_bypasses_age(self):
        stream = self.make_stream(replay=True)
        self.assertFalse(stream.receive(frame(0)))
        self.assertTrue(stream.receive(frame(2)))
        self.assertFalse(stream.receive(frame(2)))
        self.assertFalse(stream.receive(frame(1)))
        self.assertFalse(stream.receive(frame(3, [])))
        self.assertTrue(stream.receive(frame(STAMP + 30 * SECOND)))
        self.assertEqual(len(self.out), 2)

    def test_timeout_without_initial_input_and_recovery(self):
        self.wall += 100 * SECOND
        self.steady = SECOND // 2 - 1
        self.stream.poll()
        self.assertEqual(self.logs, [])
        self.steady += 1
        self.stream.poll()
        self.stream.poll()
        self.assertEqual([s.split()[0] for s in self.logs], ["raw_timeout", "valid_timeout"])
        self.assertEqual(self.out, [])
        self.assertFalse(self.stream.receive(frame()))
        self.assertTrue(self.logs[-2].startswith("raw_recovered"))
        self.assertTrue(self.stream.receive(frame(self.wall)))
        self.assertTrue(self.logs[-1].startswith("valid_recovered"))
        self.assertEqual(len(self.out), 1)

    def test_missing_measurements_are_not_a_valid_heartbeat(self):
        self.stream.receive(frame())
        for i in range(1, 5):
            self.steady = i * SECOND // 4
            self.stream.receive(frame(STAMP + i, [math.inf] * 8))
        self.stream.poll()
        msg = json.loads(self.out[-1])
        self.assertEqual(msg["d_m"], [None] * 8)
        self.assertEqual(msg["valid"], [False] * 8)
        self.assertEqual(msg["n"], [0] * 8)
        self.assertEqual(self.stream.counts["all_missing"], 4)
        self.assertEqual(sum(s.startswith("all_missing ") for s in self.logs), 1)
        self.assertIn("raw_hz=5.00 published_hz=5.00 valid_hz=1.00", self.logs[-1])
        self.assertIn("timeout=['valid']", self.logs[-1])
        self.stream.receive(frame(STAMP + 5))
        self.assertTrue(self.logs[-1].startswith("measurements_recovered"))
        self.steady += 2 * SECOND
        self.stream.poll()
        self.assertIn("raw_hz=0.50 published_hz=0.50 valid_hz=0.50", self.logs[-1])
        self.assertEqual(len(self.out), 6)

    def test_failed_publish_does_not_claim_a_valid_output(self):
        self.stream.publish = Mock(side_effect=RuntimeError("failed"))
        self.assertFalse(self.stream.receive(frame()))
        self.assertEqual(self.stream.counts["valid"], 0)
        self.stream.publish = self.out.append
        self.assertTrue(self.stream.receive(frame()))
        self.assertEqual(json.loads(self.out[0])["scan_id"], 1)

    def test_max_gaps_include_startup_and_current_silence_and_survive_recovery(self):
        self.steady = SECOND // 4
        self.stream.receive(frame())
        self.assertEqual(self.stream.max_gap_ns, dict(raw=SECOND // 4, valid=SECOND // 4))
        self.steady = SECOND
        self.stream.receive(frame())  # duplicate still counts as raw input
        self.steady += SECOND // 2
        self.stream.poll()
        self.assertIn("max_raw_gap_ms=750.0 max_valid_gap_ms=1250.0", self.logs[-1])
        self.stream.receive(frame(STAMP + 1))
        self.steady += SECOND // 4
        self.stream.receive(frame(STAMP + 2))
        self.assertEqual(self.stream.max_gap_ns, dict(raw=750_000_000, valid=1_250_000_000))

    def test_invalid_parameters_and_replay_remaps(self):
        for params in (dict(max_age_ms=0), dict(timeout_ms=-1), dict(yaw_deg=math.nan),
                       dict(max_age_ms=True), dict(replay="false")):
            with self.subTest(params=params), self.assertRaises(ValueError):
                self.make_stream(**params)
        check_topics(False, *LIVE)
        check_topics(False, "/scan", "/test/sectors")
        check_topics(True, *REPLAY)
        for pair in ((LIVE[0], REPLAY[1]), (REPLAY[0], LIVE[1]), LIVE, ("/a", "/b")):
            with self.subTest(pair=pair), self.assertRaises(ValueError):
                check_topics(True, *pair)
        with self.assertRaises(ValueError):
            check_topics(False, *REPLAY)


if __name__ == "__main__":
    unittest.main()
