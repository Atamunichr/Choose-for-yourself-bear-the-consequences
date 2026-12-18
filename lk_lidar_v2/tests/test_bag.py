"""No ROS runtime needed. Build a temporary rosbag2 from the two reference captures."""
import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from lk_lidar_v2.bag import SCAN, STRING, audit, records
from lk_lidar_v2.node import LIVE
from lk_lidar_v2.offline import frames

SAMPLES = Path(__file__).resolve().parents[2] / "S01_lidar"


def sample_bag(path):
    import numpy as np
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
    store = get_typestore(Stores.ROS2_HUMBLE)
    types = store.types
    refs = (SAMPLES/"sectors_real.jsonl").read_text(encoding="utf-8-sig").splitlines()
    with Writer(path, version=8) as writer:
        a = writer.add_connection(LIVE[0], SCAN, typestore=store)
        b = writer.add_connection(LIVE[1], STRING, typestore=store)
        for name, ref in zip(("front_near.txt", "front_far.txt"), refs):
            data, = frames(SAMPLES/name)
            header = data.pop("header")
            stamp = types["builtin_interfaces/msg/Time"](**header["stamp"])
            for key in ("ranges", "intensities"):
                data[key] = np.array(data[key], dtype=np.float32)
            scan = types[SCAN](header=types["std_msgs/msg/Header"](stamp, header["frame_id"]),
                               **data)
            t = json.loads(ref)["t_ns"]
            writer.write(a, t, store.serialize_cdr(scan, SCAN))
            writer.write(b, t+2_000_000, store.serialize_cdr(types[STRING](ref), STRING))


class BagTests(unittest.TestCase):
    @unittest.skipUnless(SAMPLES.is_dir() and importlib.util.find_spec("rosbags"),
                         "完整录包测试需要 S01 和可选依赖 rosbags")
    def test_sqlite_round_trip(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/"bag 1"
            sample_bag(path)
            report = audit(records(path, *LIVE))
            self.assertTrue(report["ok"], report)
            self.assertEqual(report["identical"], 2)
            self.assertEqual(report["recorder_delta_ms"]["median"], 2)
            self.assertEqual(audit(records(path, *LIVE), 90)["issues"], {"different": 2})
            with self.assertRaises(ValueError):
                list(records(path, "/wrong", LIVE[1]))

    def test_acquisition_time_matching_irrespective_of_recorder_order(self):
        scan = dict(header=dict(stamp=dict(sec=1, nanosec=7)), angle_min=0,
                    angle_increment=1, range_min=.05, range_max=1., ranges=[.75])
        msg = dict(t_ns=1000000007, scan_id=49, dirs="front front_left left rear_left rear rear_right right front_right".split(),
                   d_m=[.75]+[None]*7, n=[1]+[0]*7, valid=[True]+[False]*7)
        events = [("output", 2, json.dumps(msg)), ("raw", 4, scan)]
        report = audit(events)
        self.assertTrue(report["ok"])
        self.assertEqual(report["recorder_delta_ms"]["median"], -0.000002)
        self.assertIsNone(report["output"]["hz"])
        wrong = {"valid": [1]+[False]*7}
        report = audit([events[1], ("output", 5, json.dumps({**msg, **wrong}))])
        self.assertEqual(report["first_issues"][0]["fields"], ["valid"])
        report = audit(events + [events[1], ("output", 6, json.dumps(dict(msg, scan_id=51))),
                                 ("output", 7, json.dumps(dict(msg, scan_id=52, t_ns=1)))])
        self.assertEqual(report["issues"], dict(duplicate_raw=1, id_jump=1, duplicate_output=1,
                                                output_only=1, output_backwards=1))
        self.assertEqual(audit([events[1]])["issues"], dict(raw_only=1, empty_output=1))

    def test_rejects_malformed_messages_and_empty_streams(self):
        self.assertFalse(audit([])["ok"])
        events = [("output", i, text) for i, text in enumerate(
            ["{", "null", '{"t_ns":1,"t_ns":2,"scan_id":0}', '{"scan_id":0,"t_ns":true}'])]
        report = audit(events + [("raw", 4, {})])
        self.assertEqual(report["issues"], {"invalid_raw": 1, "invalid_output": 4})
        self.assertFalse(report["ok"])
