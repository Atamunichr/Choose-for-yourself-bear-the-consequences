"""No vehicle, ROS runtime or SSH client is used by these tests."""
import io
import json
import threading
import unittest
from http.client import HTTPConnection
from types import SimpleNamespace
from unittest.mock import Mock, patch

from lk_lidar_v2.mapping import desktop, vehicle
from lk_lidar_v2.mapping.live import server


class MapLauncherTests(unittest.TestCase):
    def test_sources_and_ssh_options(self):
        data = desktop.package()
        self.assertEqual(data.count(b'\n'), 1)
        files = json.loads(data)
        self.assertEqual(set(files), set(desktop.FILES))
        self.assertIn('config/lk_mapping.yaml', files)
        self.assertIn('lk_lidar_v2/mapping/vehicle.py', files)
        for name, source in files.items():
            if name.endswith('.py'):
                compile(source, name, 'exec')
                self.assertNotIn('cmd_vel', source)
        compile(desktop.BOOT, 'bootstrap', 'exec')
        command = desktop.command('ssh')
        self.assertIn('StrictHostKeyChecking=yes', command)
        self.assertIn('docker exec -i -u ubuntu MentorPi', command[-1])
        self.assertNotIn('controller.launch.py', command[-1])

    def test_ros_preflight(self):
        graph = {'/scan_raw': [SimpleNamespace(topic_type='sensor_msgs/msg/LaserScan')],
                 '/patrol/status': [SimpleNamespace(topic_type='std_msgs/msg/String')]}
        node = Mock()
        node.get_publishers_info_by_topic.side_effect = graph.get
        node.count_publishers.return_value = 0
        node.get_node_names_and_namespaces.return_value = []
        node.get_node_names.return_value = []
        vehicle.check_inputs(node)
        node.get_node_names.return_value = ['lk_personal_map']
        with self.assertRaises(RuntimeError):
            vehicle.check_inputs(node)
        node.get_node_names.return_value = []
        node.count_publishers.return_value = 1
        with self.assertRaises(RuntimeError):
            vehicle.check_inputs(node)
        node.count_publishers.return_value = 0
        graph['/scan_raw'] *= 2
        with self.assertRaises(RuntimeError):
            vehicle.check_inputs(node)
        graph['/scan_raw'].pop()
        graph['/patrol/status'].clear()
        with self.assertRaises(RuntimeError):
            vehicle.check_inputs(node)

    def test_transport_http_and_stale_data(self):
        data = json.dumps(dict(kind='实时地图', frame={'visited_m2': 1.25})).encode()
        feed = desktop.Feed()
        self.assertEqual(feed.snapshot(), b'null')
        feed.receive(io.BytesIO(b'LK_READY\n' + vehicle.packet(data)))
        self.assertTrue(feed.ready.is_set())
        self.assertTrue(feed.finished.is_set())
        http = server(feed.snapshot, port=0)
        self.addCleanup(http.server_close)
        self.addCleanup(http.shutdown)
        threading.Thread(target=http.serve_forever, daemon=True).start()
        for expected in (200, 503):
            conn = HTTPConnection('127.0.0.1', http.server_port, timeout=2)
            try:
                conn.request('GET', '/snapshot')
                res = conn.getresponse()
                self.assertEqual(res.status, expected)
                if expected == 200:
                    self.assertEqual(res.read(), data)
            finally:
                conn.close()
            feed.last -= 6

    def test_local_port_conflict_prevents_ssh(self):
        with (patch.object(desktop,'Library'),
              patch.object(desktop.shutil, 'which', return_value='ssh'),
              patch.object(desktop, 'server', side_effect=OSError),
              patch.object(desktop.subprocess, 'Popen') as spawn):
            with self.assertRaisesRegex(RuntimeError, '8765'):
                desktop.main()
            spawn.assert_not_called()

    def test_browser_only_after_ready(self):
        for ready in (False, True):
            feed = desktop.Feed()
            proc = Mock()
            proc.stdin = io.BytesIO()
            def lines():
                if ready:
                    yield b'LK_READY\n'
                    feed.finished.wait(2)
            proc.stdout = Mock()
            proc.stdout.__iter__ = lambda _: lines()
            with patch.object(desktop.webbrowser, 'open',
                              side_effect=lambda url: feed.finished.set()) as browser:
                with self.assertRaises(RuntimeError):
                    desktop.session(proc, feed, b'fake\n', 'http://127.0.0.1:8765/')
                self.assertEqual(browser.call_count, int(ready))
                self.assertTrue(proc.stdin.closed)
                proc.wait.assert_called_once()

    def test_cleanup_targets_only_owned_slam_process(self):
        child = Mock(pid=123)
        child.poll.return_value = None
        # Simulate the container's POSIX signal API on Windows.
        with (patch.object(vehicle.os, 'killpg', create=True) as signal_group,
              patch.object(vehicle.signal, 'SIGKILL', 9, create=True)):
            vehicle.stop_worker(child)
            child.poll.return_value = 0
            vehicle.stop_worker(child)
            signal_group.assert_called_once_with(123, vehicle.signal.SIGINT)
