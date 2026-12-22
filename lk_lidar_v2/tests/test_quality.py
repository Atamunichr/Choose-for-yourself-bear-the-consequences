import unittest

from lk_lidar_v2.quality import angle, near_evidence, sectors


class QualityTests(unittest.TestCase):
    def test_sector_wrap_and_unknown(self):
        data = [None]*72
        data[-4], data[4], data[5], data[0] = .25, 11, .2, 0
        front, left, empty, *_ = sectors(data)
        self.assertEqual((front["minimum"], front["observed"], front["blind"],
                          front["missing"], front["far10"]), (.25, 2, 1, 6, 1))
        self.assertEqual(left["minimum"], .2)
        self.assertIsNone(empty["median"])
        self.assertEqual(angle(71), -5)

    def test_near_is_never_discarded(self):
        b = [3.]*72
        b[71] = .08
        self.assertTrue(next(near_evidence(b, [2]*72))["suspect"])
        b[0] = None
        self.assertFalse(next(near_evidence(b, [2]*72))["suspect"])
        b[0] = .12
        self.assertEqual(len(list(near_evidence(b, b))), 2)
        self.assertEqual(b[71], .08)
