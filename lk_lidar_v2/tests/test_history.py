import unittest

from lk_lidar_v2.history import History, compare_release


class HistoryTests(unittest.TestCase):
    def test_missing_and_restore(self):
        h = History()
        def sample(i, d):
            return h.update(i, i*100_000_000, [d]*72)
        values = [1, None, None, None, 1, 1, 1, 0, .1, 2]
        self.assertEqual([sample(i, x)["states"][0] for i, x in enumerate(values, 1)],
                         ["observed", "missing", "missing", "persistent", "recovering",
                          "recovering", "observed", "blind", "near", "recovering"])
        self.assertTrue(sample(12, 1)["reset"])
        with self.assertRaises(ValueError):
            sample(12, 1)
        self.assertEqual(sample(13, 1)["streak"][0], 2)

    def test_time_gap_resets_jump_evidence(self):
        h = History()
        x = [2]*72
        h.update(1, 1, x)
        x[1] = .07
        out = h.update(2, 500000001, x)
        self.assertFalse(out["near"][0]["jump"])
        self.assertTrue(out["reset"])
        with self.assertRaises(ValueError):
            h.update(3, 2, x)

    def test_control_ticks_do_not_count_as_new_scans(self):
        def item(i, n, code="drive", v=.08):
            return dict(scan_id=n, time_s=i*.05, key="W", state="manual", reason_code=code, v_m_s=v)
        s = [item(0, 7, "gap_crawl"), item(1, 8), item(2, 8), item(3, 9), item(4, 10),
             item(5, 11, "gap_crawl"), item(6, 12, "obstacle_stop", 0), item(7, 13)]
        self.assertEqual(compare_release(s)["marked"], [True]*4+[False, True, False, False])
        self.assertEqual(compare_release(s)["extra_s"], .15)
        self.assertEqual(compare_release(s[:3]+[item(3, 10), item(4, 11)])["marked"], [True]*5)
