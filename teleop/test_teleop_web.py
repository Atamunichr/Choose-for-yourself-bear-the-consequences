#!/usr/bin/env python3
"""teleop_web.py 的离线测试：不需要 ROS、不需要小车。"""
from __future__ import annotations

import json
import threading
import unittest
import urllib.error
import urllib.request
from pathlib import Path

import teleop_web


class TwistMappingTests(unittest.TestCase):
    def test_forward_backward(self):
        lx, ly, az = teleop_web.twist_for("forward", 1.0)
        self.assertAlmostEqual(lx, teleop_web.MAX_LINEAR)
        self.assertEqual((ly, az), (0.0, 0.0))
        lx, ly, az = teleop_web.twist_for("backward", 0.5)
        self.assertAlmostEqual(lx, -teleop_web.MAX_LINEAR * 0.5)
        self.assertEqual((ly, az), (0.0, 0.0))

    def test_turn_directions(self):
        lx, ly, az = teleop_web.twist_for("turn_left", 1.0)
        self.assertEqual((lx, ly), (0.0, 0.0))
        self.assertAlmostEqual(az, teleop_web.MAX_ANGULAR)
        _, _, az = teleop_web.twist_for("turn_right", 1.0)
        self.assertAlmostEqual(az, -teleop_web.MAX_ANGULAR)

    def test_strafe_directions(self):
        # 厂家方向约定：+y 是机器人左边
        _, ly, az = teleop_web.twist_for("strafe_left", 1.0)
        self.assertAlmostEqual(ly, teleop_web.MAX_LINEAR)
        self.assertEqual(az, 0.0)
        _, ly, _ = teleop_web.twist_for("strafe_right", 1.0)
        self.assertAlmostEqual(ly, -teleop_web.MAX_LINEAR)

    def test_only_one_axis_is_nonzero(self):
        for direction in teleop_web.VALID_DIRECTIONS:
            lx, ly, az = teleop_web.twist_for(direction, 0.6)
            nonzero = sum(1 for value in (lx, ly, az) if abs(value) > 1e-12)
            self.assertLessEqual(nonzero, 1, direction)

    def test_magnitude_is_clamped_and_invalid_rejected(self):
        self.assertAlmostEqual(teleop_web.twist_for("forward", 2.0)[0], teleop_web.MAX_LINEAR)
        self.assertEqual(teleop_web.twist_for("forward", -3.0)[0], 0.0)
        self.assertEqual(teleop_web.twist_for("stop", 1.0), (0.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            teleop_web.twist_for("fly", 1.0)
        with self.assertRaises(ValueError):
            teleop_web.twist_for("forward", float("nan"))


class TeleopStateTests(unittest.TestCase):
    def test_starts_stopped(self):
        state = teleop_web.TeleopState(timeout=0.5)
        self.assertEqual(state.snapshot(now=100.0), ("stop", 0.0))

    def test_command_and_timeout(self):
        state = teleop_web.TeleopState(timeout=0.5)
        state.set_command("forward", 0.5, now=100.0)
        self.assertEqual(state.snapshot(now=100.2), ("forward", 0.5))
        self.assertEqual(state.snapshot(now=100.5), ("forward", 0.5))
        self.assertEqual(state.snapshot(now=100.51), ("stop", 0.0))

    def test_stop_clears_magnitude(self):
        state = teleop_web.TeleopState()
        state.set_command("turn_left", 1.0, now=100.0)
        state.set_command("stop", 1.0, now=100.0)
        self.assertEqual(state.snapshot(now=100.0), ("stop", 0.0))

    def test_bad_direction_rejected(self):
        state = teleop_web.TeleopState()
        with self.assertRaises(ValueError):
            state.set_command("sideways", 1.0)


class HttpApiTests(unittest.TestCase):
    def setUp(self):
        self.state = teleop_web.TeleopState(timeout=5.0)
        html_path = Path(teleop_web.__file__).resolve().with_name("teleop.html")
        self.server = teleop_web.make_http_server(self.state, html_path, "127.0.0.1", 0)
        self.port = self.server.server_address[1]
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def _post(self, path, payload):
        data = json.dumps(payload).encode("utf-8")
        request = urllib.request.Request(
            "http://127.0.0.1:%d%s" % (self.port, path), data=data,
            headers={"Content-Type": "application/json"}, method="POST")
        return urllib.request.urlopen(request, timeout=3)

    def test_index_page(self):
        with urllib.request.urlopen("http://127.0.0.1:%d/" % self.port, timeout=3) as res:
            body = res.read().decode("utf-8")
            self.assertEqual(res.status, 200)
            self.assertIn("pad-left", body)
            self.assertIn("pad-right", body)
            self.assertIn("急停 STOP", body)

    def test_sim_page(self):
        with urllib.request.urlopen("http://127.0.0.1:%d/sim" % self.port, timeout=3) as res:
            body = res.read().decode("utf-8")
            self.assertEqual(res.status, 200)
            self.assertIn('id="simulator"', body)
            self.assertIn("simcanvas", body)

    def test_cmd_round_trip(self):
        response = self._post("/api/cmd", {"direction": "strafe_left", "magnitude": 0.5})
        self.assertEqual(response.status, 200)
        self.assertEqual(self.state.snapshot()[0], "strafe_left")
        self.assertAlmostEqual(self.state.snapshot()[1], 0.5)

        with urllib.request.urlopen("http://127.0.0.1:%d/api/status" % self.port, timeout=3) as res:
            status = json.loads(res.read().decode("utf-8"))
            self.assertEqual(status["direction"], "strafe_left")
            self.assertAlmostEqual(status["max_linear"], teleop_web.MAX_LINEAR)

    def test_stop_endpoint(self):
        self._post("/api/cmd", {"direction": "forward", "magnitude": 1.0}).read()
        self.assertEqual(self.state.snapshot()[0], "forward")
        self._post("/api/stop", {}).read()
        self.assertEqual(self.state.snapshot(), ("stop", 0.0))

    def test_invalid_direction_is_400(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self._post("/api/cmd", {"direction": "fly", "magnitude": 1.0})
        self.assertEqual(ctx.exception.code, 400)
        ctx.exception.close()

    def test_unknown_path_is_404(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen("http://127.0.0.1:%d/nope" % self.port, timeout=3)
        self.assertEqual(ctx.exception.code, 404)
        ctx.exception.close()


if __name__ == "__main__":
    unittest.main()
