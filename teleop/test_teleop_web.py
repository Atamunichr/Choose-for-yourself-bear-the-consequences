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
        lx, ly, az = teleop_web.twist_for(1.0, 0.0, 0.0)
        self.assertAlmostEqual(lx, teleop_web.DEFAULT_MAX_LINEAR)
        self.assertEqual((ly, az), (0.0, 0.0))
        lx, ly, az = teleop_web.twist_for(-1.0, 0.0, 0.0)
        self.assertAlmostEqual(lx, -teleop_web.DEFAULT_MAX_LINEAR)
        self.assertEqual((ly, az), (0.0, 0.0))

    def test_turn_directions(self):
        lx, ly, az = teleop_web.twist_for(0.0, 0.0, 1.0)
        self.assertEqual((lx, ly), (0.0, 0.0))
        self.assertAlmostEqual(az, teleop_web.DEFAULT_MAX_ANGULAR)
        _, _, az = teleop_web.twist_for(0.0, 0.0, -1.0)
        self.assertAlmostEqual(az, -teleop_web.DEFAULT_MAX_ANGULAR)

    def test_strafe_directions(self):
        # 厂家方向约定：+y 是机器人左边
        _, ly, az = teleop_web.twist_for(0.0, 1.0, 0.0)
        self.assertAlmostEqual(ly, teleop_web.DEFAULT_MAX_LINEAR)
        self.assertEqual(az, 0.0)
        _, ly, _ = teleop_web.twist_for(0.0, -1.0, 0.0)
        self.assertAlmostEqual(ly, -teleop_web.DEFAULT_MAX_LINEAR)

    def test_combined_forward_and_turn_is_allowed(self):
        # 左摇杆进入中间态后，同时有 vx 和 wz
        lx, ly, az = teleop_web.twist_for(0.5, 0.0, 0.5)
        self.assertAlmostEqual(lx, 0.05)
        self.assertAlmostEqual(az, 0.25)

    def test_translational_vector_is_capped_at_one(self):
        # 斜向或叠加后，线速度向量的模长不超过 1
        for vx, vy in [(1.0, 1.0), (2.0, 0.0), (0.8, 0.8), (-2.0, -2.0)]:
            lx, ly, _ = teleop_web.twist_for(vx, vy, 0.0)
            self.assertLessEqual((lx * lx + ly * ly) ** 0.5, teleop_web.DEFAULT_MAX_LINEAR + 1e-12)

    def test_diagonal_straight_forward_have_same_speed(self):
        lx, ly, _ = teleop_web.twist_for(1.0, 1.0, 0.0)
        self.assertAlmostEqual((lx * lx + ly * ly) ** 0.5, teleop_web.DEFAULT_MAX_LINEAR, places=10)
        self.assertAlmostEqual(lx, ly)

    def test_max_linear_slider_and_hard_limit(self):
        self.assertAlmostEqual(teleop_web.twist_for(1.0, 0.0, 0.0, 0.15)[0], 0.15)
        self.assertAlmostEqual(teleop_web.twist_for(1.0, 0.0, 0.0, 0.20)[0], 0.20)
        self.assertAlmostEqual(teleop_web.twist_for(1.0, 0.0, 0.0, 5.0)[0], teleop_web.MAX_LINEAR_LIMIT)
        self.assertEqual(teleop_web.twist_for(1.0, 0.0, 0.0, 0.0)[0], 0.0)

    def test_max_angular_slider_and_limit(self):
        self.assertAlmostEqual(teleop_web.twist_for(0.0, 0.0, 1.0, 0.1, 1.0)[2], 1.0)
        self.assertAlmostEqual(teleop_web.twist_for(0.0, 0.0, 1.0, 0.1, 1.25)[2], 1.25)
        self.assertAlmostEqual(teleop_web.twist_for(0.0, 0.0, 1.0, 0.1, 9.0)[2], teleop_web.MAX_ANGULAR_LIMIT)
        self.assertEqual(teleop_web.twist_for(0.0, 0.0, 1.0, 0.1, 0.0)[2], 0.0)

    def test_bad_values_rejected(self):
        with self.assertRaises(ValueError):
            teleop_web.twist_for(float("nan"), 0.0, 0.0)
        with self.assertRaises(ValueError):
            teleop_web.twist_for("abc", 0.0, 0.0)
        with self.assertRaises(ValueError):
            teleop_web.twist_for(1.0, 0.0, 0.0, "abc")


class TeleopStateTests(unittest.TestCase):
    def test_starts_stopped(self):
        state = teleop_web.TeleopState(timeout=0.5)
        self.assertEqual(state.snapshot(now=100.0), (0.0, 0.0, 0.0, teleop_web.DEFAULT_MAX_LINEAR, teleop_web.DEFAULT_MAX_ANGULAR))

    def test_command_and_timeout(self):
        state = teleop_web.TeleopState(timeout=0.5)
        state.set_command(0.5, -0.25, 0.75, 0.15, 0.75, now=100.0)
        self.assertEqual(state.snapshot(now=100.2), (0.5, -0.25, 0.75, 0.15, 0.75))
        self.assertEqual(state.snapshot(now=100.5), (0.5, -0.25, 0.75, 0.15, 0.75))
        self.assertEqual(state.snapshot(now=100.51), (0.0, 0.0, 0.0, 0.15, 0.75))

    def test_max_linear_persists_after_stop(self):
        state = teleop_web.TeleopState()
        state.set_command(0.0, 0.0, 0.0, max_linear=0.17, now=100.0)
        state.set_command(0.0, 0.0, 0.0, now=100.1)
        self.assertAlmostEqual(state.snapshot(now=100.1)[3], 0.17)

    def test_clamps_axes_and_max_speed(self):
        state = teleop_web.TeleopState()
        state.set_command(9.0, 9.0, -9.0, 9.0, 9.0, now=100.0)
        vx, vy, wz, max_linear, max_angular = state.snapshot(now=100.0)
        self.assertAlmostEqual(wz, -1.0)
        self.assertAlmostEqual(max_linear, teleop_web.MAX_LINEAR_LIMIT)
        self.assertAlmostEqual(max_angular, teleop_web.MAX_ANGULAR_LIMIT)
        self.assertAlmostEqual((vx * vx + vy * vy) ** 0.5, 1.0)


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
            self.assertIn("left-mix", body)
            self.assertIn("allow-both", body)
            self.assertIn("max-linear", body)
            self.assertIn("max-angular", body)
            self.assertIn("var inputMode = 'gamepad'", body)
            self.assertIn("线速度 0.000 m/s · 转向 0.000 rad/s", body)
            self.assertIn('<details class="card keys">', body)
            self.assertIn("updateGamepadVisual", body)
            self.assertIn("ABXY 急停", body)
            self.assertIn("LB/LT/RB/RT", body)
            self.assertIn("body.sim-on .app", body)

    def test_sim_page(self):
        with urllib.request.urlopen("http://127.0.0.1:%d/sim" % self.port, timeout=3) as res:
            body = res.read().decode("utf-8")
            self.assertEqual(res.status, 200)
            self.assertIn('id="simulator"', body)
            self.assertIn("simcanvas", body)

    def test_cmd_round_trip(self):
        response = self._post("/api/cmd", {"vx": 0.5, "vy": -0.5, "wz": 0.25, "max_linear": 0.15, "max_angular": 0.75})
        self.assertEqual(response.status, 200)
        self.assertEqual(self.state.snapshot()[:3], (0.5, -0.5, 0.25))
        self.assertAlmostEqual(self.state.snapshot()[3], 0.15)
        self.assertAlmostEqual(self.state.snapshot()[4], 0.75)

        with urllib.request.urlopen("http://127.0.0.1:%d/api/status" % self.port, timeout=3) as res:
            status = json.loads(res.read().decode("utf-8"))
            self.assertAlmostEqual(status["vx"], 0.5)
            self.assertAlmostEqual(status["vy"], -0.5)
            self.assertAlmostEqual(status["wz"], 0.25)
            self.assertAlmostEqual(status["max_linear"], 0.15)
            self.assertAlmostEqual(status["max_linear_limit"], teleop_web.MAX_LINEAR_LIMIT)
            self.assertAlmostEqual(status["max_angular"], 0.75)
            self.assertAlmostEqual(status["max_angular_limit"], teleop_web.MAX_ANGULAR_LIMIT)

    def test_stop_endpoint(self):
        self._post("/api/cmd", {"vx": 1.0, "vy": 0.0, "wz": 0.0}).read()
        self.assertEqual(self.state.snapshot()[:3], (1.0, 0.0, 0.0))
        self._post("/api/stop", {}).read()
        self.assertEqual(self.state.snapshot()[:3], (0.0, 0.0, 0.0))

    def test_invalid_axes_is_400(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            self._post("/api/cmd", {"vx": "abc", "vy": 0.0, "wz": 0.0})
        self.assertEqual(ctx.exception.code, 400)
        ctx.exception.close()

    def test_unknown_path_is_404(self):
        with self.assertRaises(urllib.error.HTTPError) as ctx:
            urllib.request.urlopen("http://127.0.0.1:%d/nope" % self.port, timeout=3)
        self.assertEqual(ctx.exception.code, 404)
        ctx.exception.close()


if __name__ == "__main__":
    unittest.main()
