"""Patrol snapshot, graph and offline-only regression tests. No ROS or SSH."""
import io
import json
import math
import tempfile
import threading
import unittest
import contextlib
from http.client import HTTPConnection
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from lk_lidar_v2.mapping import desktop, vehicle
from lk_lidar_v2.mapping.archive import Library, Recorder, last_pose
from lk_lidar_v2.mapping.coverage import Grid
from lk_lidar_v2.mapping.live import server, snapshot


def frame(segment=0):
    g = Grid(12, 10, .1, 1, 2, math.pi/2)
    points = [(1, .65, 2.25, .5, 'auto', 1), (2, .55, 2.35, .75, 'manual', 2)]
    return dict(**snapshot(g, [2]*120, points, .1, '', False), kind='实时地图',
                note='test', wall_time=100, segment=segment)


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.lib = Library(self.root)
        self.rec = Recorder(self.lib)
        self.feed = desktop.Feed()
        self.feed.recorder = self.rec
        self.raw = {'data': b'ab'*180000, 'posegraph': b'xyz'*54000}

    def test_first_minute_same_minute_and_exit(self):
        with patch('time.monotonic', return_value=100) as clock:
            self.rec.observe(frame())
            clock.return_value = 159
            self.rec.observe(frame())
            self.assertEqual(len(self.lib.listing()['items']), 1)
            clock.return_value = 160
            self.rec.observe(frame())
            first = self.rec.save('manual', '巡逻', '同一分钟')
            second = self.rec.save('manual', '巡逻')
            self.assertNotEqual(first, second)
            self.rec.close()
            self.rec.close()
        items = Library(self.root).listing()['items']
        self.assertEqual([v['kind'] for v in items], ['automatic','manual','manual','automatic','automatic'])
        self.assertRegex(items[0]['stamp'], r'^\d{4}-\d\d-\d\d \d\d:\d\d$')
        self.assertEqual(self.lib.get(first), frame())
        self.assertEqual(self.lib.get(first)['frame']['path'][-1][3], 'manual')
        self.lib.edit(second, '改名')
        self.assertEqual(self.lib.listing()['items'][1]['name'], '改名')
        self.lib.edit(second, None)
        with self.assertRaises(ValueError):
            self.lib.get(second)

    def test_segment_change_and_old_version_unchanged(self):
        self.rec.observe(frame())
        self.rec.observe(frame(1))
        items = self.lib.listing()['items']
        self.assertEqual(len(items), 3)
        self.assertNotEqual(items[0]['session'], items[1]['session'])
        self.assertEqual(self.lib.get(items[1]['id'])['segment'], 0)

    def test_graph_roundtrip_and_resume_with_fresh_session(self):
        prefix = self.root/'temp'
        for ext, raw in self.raw.items():
            Path(str(prefix)+'.'+ext).write_bytes(raw)
        self.rec.observe(frame())
        key = self.rec.pending
        self.feed.receive(io.BytesIO(b''.join(vehicle.graph_packets(key, prefix))
                                     + f'LK_DONE {key}\n'.encode()))
        self.assertEqual(self.lib.graph(key), self.raw)
        for value, expected in zip(last_pose(self.lib.get(key)), (.55, 2.35, .75)):
            self.assertAlmostEqual(value, expected)
        with patch('builtins.input', side_effect=[str(key), '1，2，90', 'YES']):
            parent, restore = desktop.restore_input(self.lib)
        self.assertEqual(parent, key)
        writes = {}
        with patch.object(Path, 'write_bytes', lambda path, data: writes.update({path.suffix[1:]:data})):
            args = vehicle.restore_args(json.loads(desktop.package(restore))['restore'])
        self.assertEqual(writes, self.raw)
        self.assertAlmostEqual(json.loads(args[-1].split(':=')[1])[2], math.pi/2)
        other = Recorder(self.lib, parent=key)
        other.observe(frame())
        row = self.lib.listing()['items'][0]
        self.assertEqual(row['parent'], key)
        self.assertNotEqual(row['session'], self.rec.session)

    def test_incomplete_graph_keeps_snapshot(self):
        self.rec.observe(frame())
        key = self.rec.pending
        self.feed.graph_line(f'LK_SUM {key} data bad'.encode())
        self.assertIn('校验失败', self.rec.error)
        with self.assertRaises(ValueError):
            self.lib.graph(key)
        self.assertEqual(self.lib.get(key), frame())
        new = self.rec.save('manual')
        self.feed.graph_line(f'LK_FAIL {key}'.encode())
        self.assertEqual(self.rec.pending, new)
        self.feed.graph_line(f'LK_FAIL {new}'.encode())
        self.assertIsNone(self.rec.pending)

    def test_vehicle_job_through_desktop(self):
        def service(req):
            for ext, raw in self.raw.items():
                Path(req.filename + '.' + ext).write_bytes(raw)
            return Mock(done=lambda: True, result=lambda: SimpleNamespace(result=0))
        writer = vehicle.GraphWriter.__new__(vehicle.GraphWriter)
        writer.client = Mock(call_async=service)
        writer.request = SimpleNamespace
        writer.job = None
        self.rec.observe(frame())
        key, segment = self.rec.requests.get_nowait()
        view = SimpleNamespace(points=[1], segment=0)
        stream = io.BytesIO()
        # The real process uses unbuffered binary stdout under python3 -Bu.
        with contextlib.redirect_stdout(io.TextIOWrapper(stream, encoding='utf8', write_through=True)) as out:
            writer.start(key, segment, view)
            for _ in range(50):
                writer.step()
                if writer.job is None:
                    break
            out.detach()
        stream.seek(0)
        self.feed.receive(stream)
        self.assertEqual(self.lib.graph(key), self.raw)

    def test_timeout_and_disk_failure_keep_previous_version(self):
        self.rec.observe(frame())
        self.rec.deadline = -1
        self.rec.observe(frame())
        self.assertIn('超时', self.rec.error)
        self.rec.due = 0
        with patch.object(self.lib, 'save', side_effect=OSError('disk full')):
            self.rec.observe(frame())
        self.assertIn('disk full', self.rec.error)
        self.assertEqual(self.lib.get(1), frame())

    def test_no_stale_or_offline_write(self):
        with self.assertRaises(ValueError):
            self.rec.save('manual')
        self.rec.observe(frame())
        self.rec.last -= 10
        with self.assertRaises(ValueError):
            self.rec.api('/save', {})
        with self.assertRaises(ValueError):
            Recorder(self.lib, offline=True).api('/save', {})
        with patch.object(desktop, 'history') as history, patch.object(desktop, 'command') as ssh:
            desktop.main(history_only=True)
            history.assert_called_once()
            ssh.assert_not_called()

    def test_http_origin_and_archive(self):
        self.rec.observe(frame())
        http = server(self.feed.snapshot, port=0, archive=self.rec)
        self.addCleanup(http.server_close)
        self.addCleanup(http.shutdown)
        threading.Thread(target=http.serve_forever, daemon=True).start()
        def call(path, origin=None):
            conn = HTTPConnection('127.0.0.1', http.server_port, timeout=3)
            try:
                if origin:
                    conn.request('POST', path, b'{}', {'Origin': origin, 'X-Patrol':'archive'})
                else:
                    conn.request('GET',path)
                response = conn.getresponse()
                return response.status, response.read()
            finally:
                conn.close()
        self.assertEqual(call('/save','http://other')[0],403)
        self.assertEqual(call('/save')[0],404)
        code, body = call('/save', f'http://127.0.0.1:{http.server_port}')
        self.assertEqual(code,200)
        key = json.loads(body)['id']
        self.assertEqual(json.loads(call('/version?id='+str(key))[1]),frame())
        self.assertEqual(len(json.loads(call('/versions')[1])['items']),2)
        self.assertIn(b'id="library"',call('/')[1])
