import json
import math
import sys
import unittest
from pathlib import Path

from lk_lidar.core import measure, Stream
from lk_lidar.offline import frames

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from patrol_interfaces.contract import check


def sample(ranges, a=0, step=45):
    return dict(header={"stamp": {"sec": 1, "nanosec": 1}},
                ranges=ranges, range_min=.05, range_max=12.,
                angle_min=math.radians(a), angle_increment=math.radians(step))


class Tests(unittest.TestCase):
    def test_real(self):
        path = ROOT / "S01_lidar"
        ref = list(map(json.loads, (path/"sectors_real.jsonl").read_text("utf-8-sig").splitlines()))
        self.assertEqual(len(ref), 2)
        for i, name in enumerate(["front_near.txt", "front_far.txt"]):
            scan, = frames(path/name)
            msg, _, _, mid = measure(scan, i+1)
            self.assertEqual(check("sectors", msg), ref[i])
            self.assertAlmostEqual(mid, [.587, .902][i])

    def test_edges(self):
        msg = measure(sample(list(range(1, 9)), -22.5), 1)[0]
        self.assertEqual(msg["d_m"], list(range(1, 9)))

    def test_wrap_min(self):
        msg = measure(sample([2, .05, 3], 359, 1), 1)[0]
        self.assertEqual((msg["n"][0], msg["d_m"][0]), (3, .05))

    def test_reverse_offset(self):
        msg = measure(sample([1, 2, 3], 0, -45), 1, 45)[0]
        self.assertEqual(msg["d_m"], [2, 1, None, None, None, None, None, 3])

    def test_invalid(self):
        msg = measure(sample([0, -1, math.nan, math.inf, .049, 12.1]), 1)[0]
        self.assertFalse(any(check("sectors", msg)["valid"]))
        self.assertEqual(measure(sample([12]), 1)[0]["d_m"][0], 12)

    def test_bad_header(self):
        for s in [sample([]), sample([1], step=0), sample([1], a=math.nan)]:
            self.assertRaises(ValueError, measure, s, 1)

    def test_stale(self):
        stream = Stream(0)
        self.assertRaises(ValueError, stream.accept, sample([1]), 1, clock_ns=5*10**9)
        self.assertEqual(stream.seq, 0)

    def test_stream(self):
        stream = Stream(0)
        s = sample([1])
        stream.accept(s, .1)
        self.assertRaises(ValueError, stream.accept, s, .2)
        s["header"]["stamp"]["nanosec"] = 0
        self.assertRaises(ValueError, stream.accept, s, .3)
        self.assertEqual(stream.stats(5)["max_gap_s"], 4.9)
        self.assertEqual(stream.seq, 1)
        s["header"]["stamp"]["sec"] = 2
        self.assertEqual(stream.accept(s, 6)["scan_id"], 2)
        self.assertEqual(stream.stats(7)["max_gap_s"], 5.9)
