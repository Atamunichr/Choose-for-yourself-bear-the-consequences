import os
from pathlib import Path
import tempfile
import unittest
from zipfile import ZipFile

from lk_lidar_v2.records import distance_list, parse_csv, load_session

DEFAULT = Path(__file__).resolve().parent.parent.parent.parent / "records.zip"
RECORD = Path(os.environ.get("LK_SAMPLE_1221", DEFAULT))


class ReaderTests(unittest.TestCase):
    def test_reject_bad_bins(self):
        for distances in ([1], [False]*72, [-1]*72, [float("inf")]*72):
            with self.assertRaises(ValueError):
                distance_list(distances, 72)
        self.assertEqual(distance_list([0]*72, 72), [0]*72)

    def test_bad_csv_and_time(self):
        for bad in ("tick,tick\n", "time_s,x_m,y_m,yaw_rad,state\n2,3,1,2,test\n1,0,0,0,t",
                    "time_s,x_m,y_m,yaw_rad,state\n1,nan,0,0,s"):
            with self.assertRaises(ValueError):
                list(parse_csv("trajectory", bad))

    def test_ambiguous_sessions(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td) / "two.zip"
            with ZipFile(path, "w") as z:
                z.writestr("a/radar.csv", "")
                z.writestr("b/radar.csv", "")
            with self.assertRaisesRegex(ValueError, "--session"):
                load_session(path)
            with self.assertRaisesRegex(ValueError, "a/session.json"):
                load_session(path, "a")

    @unittest.skipUnless(RECORD.is_file(), "需要 12 月 21 日记录")
    def test_real_data(self):
        data = load_session(RECORD, "20261221_165034_328469_live")
        self.assertEqual([len(data[k]) for k in ("radar", "status", "events", "trajectory")],
                         [1807, 2906, 203, 2906])
        self.assertEqual(data["radar"][0]["t_ns"], 1787077684363956360)
