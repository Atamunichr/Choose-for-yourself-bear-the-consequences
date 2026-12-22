import math
import unittest
from lk_lidar_v2.mapping.coverage import Grid, continuous, metrics, ray
from lk_lidar_v2.mapping.live import snapshot, mode_at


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
