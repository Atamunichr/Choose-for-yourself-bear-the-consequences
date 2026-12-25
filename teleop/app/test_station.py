"""Offline tests. All transport calls are replaced; no ROS or hardware required."""
import json
import math
import tempfile
import time
import unittest
import zlib
from pathlib import Path
from unittest.mock import Mock, patch

from archive import encode
from car_run import drivers
from model import Grid, Track, scan_points
from station import Station


def example():
    track = Track()
    track.update(Grid(10, 10, 0.1, 0, 0), bytes([1, 0] + [2] * 98))
    track.point(1, 0.4, 0.4, 0, "leg1")
    track.point(2, 0.5, 0.4, 0, "leg1")
    return track


class TrackTests(unittest.TestCase):
    def test_scan(self):
        points = scan_points(
            [2, math.inf, math.nan, 0.01, 20], 0, 0.1, 0.1, 12, (1, 2, 0)
        )
        self.assertEqual(points, [[3, 2]])

    def test_restore_and_grid_shift(self):
        source = example()
        frame = source.frame()
        track = Track()
        track.restore(frame)
        self.assertEqual(track.frame()["green"], frame["green"])
        track.point(0.1, 0.8, 0.8, 0, "leg2")
        self.assertAlmostEqual(track.distance, 0.1)
        track.update(Grid(11, 10, 0.1, -0.1, 0), bytes([2] * 110))
        self.assertIn(4 * 11 + 5, track.frame()["green"])
        track.point(0.2, 1.5, 0.1, 0, "leg2")
        self.assertTrue(track.problem)
        self.assertEqual(len(track.path), 3)

    def test_mismatch_freezes(self):
        track = example()
        before = track.cells
        for _ in range(4):
            track.match([[0, 0]] * 30, (0.5, 0.5, 0))
        track.update(track.grid, bytes(100))
        self.assertTrue(track.problem)
        self.assertEqual(track.cells, before)


class StationTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        transport = patch(
            "station.exchange", side_effect=AssertionError("unexpected transport")
        )
        self.tx = transport.start()
        self.addCleanup(transport.stop)
        self.root = Path(temp.name)
        self.app = Station(
            self.root,
            demo=dict(example().frame(), kind="live", session="car", ready=True),
        )

    def fake_live(self):
        self.app.live = True
        self.app.car_id = "car"
        self.app.last_ok = time.monotonic()
        self.tx.side_effect = None
        self.tx.return_value = b"graph"

    def test_preview_stays_local_and_manual_saves_independent(self):
        a = self.app
        self.assertFalse(a.control("/api/status")["live"])
        for path in ("/api/arm", "/api/cmd", "/api/stop"):
            with self.assertRaises(ValueError):
                a.control(path, {})
        with self.assertRaises(ValueError):
            a.restart()
        a.auto(a.next_save)
        first = a.save("manual", "first", force=True)
        second = a.save("manual", "second", force=True)
        self.assertNotEqual(first, second)
        self.assertEqual(len(a.lib.listing()["items"]), 2)
        self.assertEqual(a.lib.get(first)["cells"], a.frame["cells"])
        a.lib.edit(second, "changed")
        a.lib.edit(first)
        entries = Station(self.root).lib.listing()["items"]
        self.assertEqual([v["name"] for v in entries], ["changed"])
        with self.assertRaises(ValueError):
            a.lib.get(first)
        self.tx.assert_not_called()

    def test_minute_retry_and_disconnect(self):
        self.fake_live()
        a = self.app
        now = a.next_save
        a.auto(now - 1)
        self.tx.assert_not_called()
        self.tx.side_effect = TimeoutError("graph")
        a.auto(now)
        self.assertIn("预览", a.error)
        self.tx.side_effect = None
        a.auto(now + 60)
        a.auto(now + 120)
        self.assertEqual([v["full"] for v in a.lib.listing()["items"]], [1, 1, 0])
        self.assertFalse(a.error)
        a.disconnected.set()
        with self.assertRaises(ValueError):
            a.control("/api/arm", {})
        a.auto(now + 180)
        self.assertFalse(a.view()["ready"])
        self.assertEqual(self.tx.call_count, 3)

    def test_resume_is_a_branch(self):
        self.fake_live()
        a = self.app
        old = a.session
        key = a.save("manual", force=True)
        self.assertEqual(a.lib.get(key, True), b"graph")
        self.tx.return_value = encode(dict(armed=True))
        with self.assertRaises(ValueError):
            a.restart(key, [0, 0, 0])
        self.assertEqual(a.session, old)
        self.tx.side_effect = [encode(dict(armed=False)), encode(dict(session="new"))]
        a.restart(key, [0.5, 0.4, 0])
        self.assertEqual(a.parent, key)
        self.assertNotEqual(a.session, old)
        self.assertEqual(a.lib.get(key)["session"], old)
        self.assertEqual(self.tx.call_args.args[2]["pose"], [0.5, 0.4, 0])
        self.assertFalse(a.frame)

    def test_poll_ignores_delayed_frame_after_switch(self):
        self.fake_live()
        a = self.app

        def reply(*args, **kwargs):
            a.end.set()
            a.frame = {}
            a.car_id = "new"
            return zlib.compress(encode(dict(session="car", revision=99)))

        self.tx.side_effect = reply
        a.poll()
        self.assertEqual(a.frame, {})
        self.assertEqual(a.car_id, "new")

    def test_drivers(self):
        node = Mock()
        node.get_node_names.return_value = []
        node.count_publishers.return_value = node.count_subscribers.return_value = 0
        self.assertEqual(drivers(node, False), [])
        self.assertEqual(len(drivers(node, True)), 2)
        node.count_publishers.side_effect = lambda topic: int(topic == "/cmd_vel")
        with self.assertRaises(RuntimeError):
            drivers(node, True)
