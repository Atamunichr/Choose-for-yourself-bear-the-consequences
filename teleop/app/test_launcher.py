"""Launcher verification. No SSH processes, driver starts or real forwarding."""
import http.client
import json
import tempfile
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import patch, Mock

import launcher
from station import API


class LaunchTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        for name in ("start_car.run", "station.exchange"):
            guard = patch(name, side_effect=AssertionError("unexpected vehicle call"))
            guard.start()
            self.addCleanup(guard.stop)
        self.connector = Mock()
        self.app = launcher.Dashboard(self.root, {"kind": "demo"}, self.connector)
        self.addCleanup(self.app.shutdown)

    def test_entry_modes(self):
        with patch("launcher.ThreadingHTTPServer") as http, patch(
            "launcher.Dashboard"
        ) as app, patch("launcher.sample", return_value={}), patch(
            "launcher.webbrowser.open"
        ) as browser:
            for args in ([], ["--step"]):
                launcher.main(args)
                app.return_value.connect.assert_not_called()
            launcher.main(["--auto"])
            app.return_value.connect.assert_called_once_with("drivers")
            self.assertEqual(browser.call_count, 3)
            self.assertEqual(http.return_value.serve_forever.call_count, 3)

    def test_occupied_port_never_connects(self):
        with patch("launcher.ThreadingHTTPServer", side_effect=OSError()), patch(
            "launcher.Dashboard"
        ) as app:
            with self.assertRaises(SystemExit):
                launcher.main(["--auto"])
            app.assert_not_called()

    def test_offline_and_explicit_connect(self):
        server = ThreadingHTTPServer(("127.0.0.1", 0), API)
        server.dashboard = self.app
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

        def call(path, data=None, token="", origin=None):
            conn = http.client.HTTPConnection(
                "127.0.0.1", server.server_port, timeout=2
            )
            try:
                conn.request(
                    "GET" if data is None else "POST",
                    path,
                    None if data is None else json.dumps(data),
                    {
                        "X-LK-Page": token,
                        "Origin": origin or f"http://127.0.0.1:{server.server_port}",
                    },
                )
                r = conn.getresponse()
                return r.status, r.read()
            finally:
                conn.close()

        key = self.app.page
        for path in (
            "/",
            "/api/link",
            "/api/map",
            "/api/status",
            "/sim",
            "/archives",
            "/archives/api/versions",
        ):
            code, data = call(path)
            self.assertEqual(code, 200)
            if path == "/":
                self.assertIn(key.encode(), data)
        opts = {"mode": "drivers"}
        self.assertEqual(call("/api/connect")[0], 404)
        self.assertEqual(call("/api/connect", opts, key, "http://elsewhere")[0], 403)
        self.assertEqual(call("/api/connect", opts, "expired")[0], 409)
        self.assertEqual(call("/archives/api/connect", opts, key)[0], 409)
        self.assertEqual(call("/api/connect", {}, key)[0], 409)
        self.connector.assert_not_called()
        self.connector.side_effect = lambda allow, cancel, ready: cancel.wait(3)
        self.assertEqual(call("/api/connect", opts, key)[0], 200)
        self.assertEqual(call("/api/connect", opts, key)[0], 409)
        self.assertEqual(call("/api/disconnect", {}, key)[0], 200)
        self.app.worker.join(2)
        self.assertEqual(self.app.state, "offline")
        self.assertNotEqual(key, self.app.page)
        self.connector.assert_called_once()
        self.assertTrue(self.connector.call_args.args[0])

    def test_failure_no_retry(self):
        self.connector.side_effect = RuntimeError("mock failure")
        self.app.connect("reuse")
        self.app.worker.join(2)
        self.assertEqual(self.app.state, "offline")
        self.assertEqual(self.app.message, "mock failure")
        self.connector.assert_called_once()
        self.assertFalse(self.connector.call_args.args[0])

    def test_live_then_disconnect(self):
        started = threading.Event()
        self.connector.side_effect = lambda allow, cancel, ready: ready(
            threading.Event()
        )
        with patch("launcher.Station.poll", side_effect=started.set), patch(
            "launcher.Station.control"
        ) as control:
            self.app.connect("reuse")
            self.assertTrue(started.wait(2))
            self.assertEqual(self.app.state, "online")
            self.assertTrue(self.app.current.live)
            control.assert_not_called()
            self.app.disconnect()
            self.app.worker.join(2)
            self.assertEqual(self.app.current, self.app.preview)
            self.assertEqual(self.app.state, "offline")
            control.assert_called_once_with("/api/stop", {})
