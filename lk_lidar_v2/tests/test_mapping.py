import json
import math
import threading
import unittest
from http.client import HTTPConnection
from types import SimpleNamespace

from lk_lidar_v2.mapping.coverage import Grid, continuous, metrics, ray
from lk_lidar_v2.mapping.live import LiveMap, normalize_status, server, snapshot, mode_at


class Mapping(unittest.TestCase):
    def test_area(self):
        seen = {0,1,2,16,17}
        self.assertEqual(metrics(set(range(12)),seen,.1),dict(visited_m2=.03,remaining_m2=.09,percent=25))
        self.assertEqual(metrics(set(range(15)),seen,.1)['percent'],20)
        self.assertIsNone(metrics(set(),seen,.1)['percent'])

    def test_transform(self):
        g = Grid(5,4,.1,-2,-3,math.pi/2)
        self.assertEqual(list(g.disk(-2.05,-2.95,.04)),[0])
        self.assertEqual(list(g.disk(-2.05,-3.15,.04)),[])
        self.assertEqual(list(ray(2,0,0,0)),[(2,0),(1,0)])

    def test_modes(self):
        s = [(1,'auto',2),(1.2,'auto',2),(1.4,'manual',3)]
        self.assertEqual(mode_at(s,1.1),('auto',2))
        for t in (0,1.3,2):
            self.assertEqual(mode_at(s,t)[0],'unknown')

    def test_gaps(self):
        a = (0,.05,.05,0,'auto',1)
        for b in [(2,.05,.05,0,'auto',1),(.1,.45,.05,0,'auto',1),(.1,.05,.05,0,'auto',2)]:
            self.assertFalse(continuous(a,b))
        points = [a,(.1,.05,.05,0,'auto',1),(.2,.25,.05,0,'manual',2)]
        for x,k in [(0,0),(-.1,1)]:
            f = snapshot(Grid(5,4,.1,x,0),[2]*20,points,.04,'',False)['frame']
            self.assertEqual(f['green'],[k])

def _grid(w=20, h=20):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id='lk_map'),
        info=SimpleNamespace(width=w, height=h, resolution=.1,
            origin=SimpleNamespace(position=SimpleNamespace(x=0., y=0.),
                orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))),
        data=[0] * (w * h))


def _pose(t, x, y):
    return SimpleNamespace(header=SimpleNamespace(frame_id='lk_map',
            stamp=SimpleNamespace(sec=int(t), nanosec=int(round((t-int(t))*1e9)))),
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y),
            orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))))


def _status(t, mode='AUTO', epoch=1, dry_run=False):
    return json.dumps(dict(t_ns=round(t*1e9), mode=mode, epoch=epoch, dry_run=dry_run))


class LiveMapTests(unittest.TestCase):
    def test_team_status_contract(self):
        # team /patrol/status has no source field and uses uppercase mode names
        self.assertEqual(normalize_status(dict(t_ns=1_000_000_000, mode='AUTO', epoch=2, dry_run=False)),
                         (1.0, 'auto', 2))
        for mode in ('idle', 'manual', 'auto', 'fault', 'estop'):
            self.assertEqual(normalize_status(dict(t_ns=1, mode=mode.upper(), epoch=0, dry_run=False))[1], mode)
        self.assertEqual(normalize_status(dict(t_ns=1, mode='AUTO', epoch=0, dry_run=True))[1], 'unknown')
        self.assertEqual(normalize_status(dict(t_ns=1, mode='AUTO', epoch=0, dry_run=False,
                                              source='record'))[1], 'unknown')
        self.assertEqual(normalize_status(dict(t_ns=1, state='auto', epoch=0, dry_run='False',
                                              source='live'))[1], 'auto')
        for bad in (dict(t_ns=0, mode='AUTO', epoch=0), dict(t_ns=1, mode='BOGUS', epoch=0),
                    dict(t_ns=1, mode='AUTO')):
            with self.assertRaises((KeyError, ValueError)):
                normalize_status(bad)

    def test_live_map_flow_counts_auto(self):
        m = LiveMap(.05)
        self.assertTrue(m.receive_grid(_grid()))
        for i in range(10):
            self.assertTrue(m.read_status(_status(1.0 + i*.1)))
        self.assertTrue(m.receive_pose(_pose(1.0, .25, .25)))
        self.assertTrue(m.receive_pose(_pose(1.2, .35, .25)))
        self.assertTrue(m.refresh(1.5))
        d = json.loads(m.body)
        self.assertEqual(d['kind'], '实时地图')
        self.assertEqual(d['frame']['path'][0][3], 'auto')
        self.assertGreater(d['frame']['visited_m2'], 0)
        self.assertTrue(d['frame']['green'])
        self.assertIn('wall_time', d)

    def test_dry_run_does_not_count_footprint(self):
        m = LiveMap(.05)
        self.assertTrue(m.receive_grid(_grid()))
        for i in range(10):
            self.assertTrue(m.read_status(_status(1.0 + i*.1, dry_run=True)))
        self.assertTrue(m.receive_pose(_pose(1.0, .25, .25)))
        self.assertTrue(m.receive_pose(_pose(1.2, .35, .25)))
        self.assertTrue(m.refresh(1.5))
        d = json.loads(m.body)
        self.assertEqual(d['frame']['visited_m2'], 0)
        self.assertEqual({p[3] for p in d['frame']['path']}, {'unknown'})

    def test_http_endpoints(self):
        payload = b'{"kind":"\xe5\xae\x9e\xe6\x97\xb6\xe5\x9c\xb0\xe5\x9b\xbe"}'
        http = server(lambda: payload, port=0)
        threading.Thread(target=http.serve_forever, daemon=True).start()
        self.addCleanup(http.server_close)
        self.addCleanup(http.shutdown)
        port = http.server_address[1]
        for path, expected in (('/snapshot', payload), ('/', None)):
            conn = HTTPConnection('127.0.0.1', port, timeout=5)
            conn.request('GET', path + '?x=1')
            res = conn.getresponse()
            got = res.read()
            self.assertEqual(res.status, 200)
            self.assertEqual(res.getheader('Cache-Control'), 'no-store')
            if expected is not None:
                self.assertEqual(got, expected)
            else:
                self.assertIn(b'<canvas id="map">', got)
            conn.close()
        conn = HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/no-such-page')
        self.assertEqual(conn.getresponse().status, 404)
        conn.close()
