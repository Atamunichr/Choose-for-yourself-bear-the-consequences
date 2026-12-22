import json
import tempfile
from zipfile import ZipFile
import csv
import io
from pathlib import Path
import unittest

from lk_lidar_v2.diagnostics import export
from lk_lidar_v2.records import load_session
from test_records import RECORD


class ReportTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "export"

    def test_portable_zip_roundtrip(self):
        path = self.path.parent / "test.zip"
        with ZipFile(path, "w") as z:
            def write(name, rows):
                buf = io.StringIO(newline="")
                csv.writer(buf).writerows(rows)
                z.writestr("records/session/" + name, buf.getvalue().encode("utf-8-sig"))
            z.writestr("records/session/session.json", '{"format":2}')
            write("radar.csv", [["time_s", "scan_id", "t_ns", "d_m_8", "bins_72"],
                                [0, 10, 123, json.dumps([2]*8), json.dumps([2]*72)]])
            write("status.csv", [
                "time_s scan_id tick key state reason reason_code v_m_s w_rad_s vy_m_s scan_Hz loop_Hz".split(),
                [0, 10, 2, "W", "manual", "直行", "drive", .08, 0, 0, 10, 20]])
            write("trajectory.csv", [["time_s", "x_m", "y_m", "yaw_rad", "state"]])
            write("events.csv", [["time_s", "tick", "state", "reason", "event", "scan_id"]])
        result = export(load_session(path), self.path)
        self.assertEqual(result["mismatches"], 0)
        self.assertEqual(result["trajectory"], 0)
        self.assertTrue((self.path / "viewer.html").is_file())

    def test_zero_blind_and_different_and_missing(self):
        data = dict(session="</script><script>check()", trajectory=[], events=[],
                    radar=[dict(time_s=0, scan_id=3, t_ns=1787050250515701912,
                                bins_72=[0]+[1]*71, d_m_8=[2, 2]+[1]*6)],
                    status=[dict(time_s=0, scan_id=4, state="manual", reason="test",
                                 key="W", tick=1, v_m_s=0., w_rad_s=0., vy_m_s=0.,
                                 reason_code="neutral", scan_Hz=1, loop_Hz=1)])
        s = export(data, self.path)
        self.assertEqual((s["blind_sectors"], s["mismatches"], s["unpaired_status"]), (1, 1, 1))
        html = (self.path / "viewer.html").read_text("utf8")
        self.assertNotIn(data["session"], html)
        self.assertIn('"1787050250515701912"', html)
        with self.assertRaises(FileExistsError):
            export(data, self.path)

    @unittest.skipUnless(RECORD.is_file(), "需要 12 月 21 日记录")
    def test_all_field_records(self):
        data = load_session(RECORD, "20261221_165034_328469_live")
        s = export(data, self.path)
        self.assertEqual([s[k] for k in ("mismatches", "unpaired_status", "skipped_ids",
                                         "near_frames", "suspect_frames", "front_far10")],
                         [0, 0, 9, 11, 7, 409])
        self.assertEqual([x["runs"] for x in s["comparison"]], [71, 34, 23, 21])
        self.assertAlmostEqual(s["comparison"][2]["extra_s"], 7.855)
        with (self.path / "quality.jsonl").open(encoding="utf8") as handle:
            near = []
            for orig, line in zip(data["radar"], handle, strict=True):
                item = json.loads(line)
                self.assertEqual(item["bins_72"], orig["bins_72"])
                self.assertEqual(item["d_m_8"], orig["d_m_8"])
                self.assertEqual(item["t_ns"], orig["t_ns"])
                near.extend(x["angle_deg"] for x in item["near"])
        self.assertEqual(near.count(-5), 9)
