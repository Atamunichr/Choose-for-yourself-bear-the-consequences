import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from lk_lidar_v2.inspect_ros import (CMD, OTHER, MOTOR, SCAN72, STATUS, LASER, STRING,
                                      graph_issues, observe, scan72, summary)


def endpoint(name, kind=STRING):
    return SimpleNamespace(node_name=name, topic_type=kind)


class InspectTests(unittest.TestCase):
    def setUp(self):
        self.graph = {CMD: [], OTHER: [], MOTOR: [endpoint("odom_publisher")],
                      "/scan_raw": [endpoint("MS200", LASER)], SCAN72: [],
                      "/patrol/sectors": [], STATUS: []}

    def issues(self, active=False):
        return graph_issues(self.graph, "/scan_raw", "/patrol/sectors", active)

    def test_conflicts(self):
        self.assertFalse(self.issues())
        self.graph["/scan_raw"] *= 2
        self.graph[OTHER] = [endpoint("other")]
        self.graph[CMD] = [endpoint("old")]
        self.graph[MOTOR] = []
        self.assertGreaterEqual(len(self.issues()), 4)

    def test_team_detection(self):
        self.assertTrue(self.issues(True))
        for topic in (SCAN72, "/patrol/sectors", STATUS):
            self.graph[topic] = [endpoint("patrol_supervisor")]
        self.assertFalse(self.issues(True))
        self.assertTrue(self.issues())
        self.graph[SCAN72] = [endpoint("another_node")]
        self.assertTrue(self.issues(True))

    def test_timing(self):
        self.assertEqual(summary([0, .1, .2], 0, 200, 100)["hz"], 10)
        for args in [([], 0, 0, 0), ([0, .1], 1, 0, 0),
                     ([0, .1], 0, 400, 0), ([0, .3], 0, 120, 300)]:
            self.assertTrue(summary(*args)["issues"])

    def test_reject_wrong_version_and_short_array(self):
        for p in (dict(version=1), dict(version=2, scan_id=1, t_ns=1, bins=[])):
            with self.assertRaises(ValueError):
                scan72(json.dumps(p))

    def test_bounded_subscription_only(self):
        node = Mock()
        for topic in (SCAN72, "/patrol/sectors", STATUS):
            self.graph[topic] = [endpoint("patrol_supervisor")]
        node.get_publishers_info_by_topic.side_effect = lambda t: self.graph.get(t, [])
        node.get_subscriptions_info_by_topic.return_value = [endpoint("odom_publisher")]
        clock = [0.]
        def spin(n, timeout_sec):
            clock[0] += .1
            idx = round(clock[0]*10)
            packet = dict(version=2, scan_id=idx, t_ns=idx*100000000, bins=[1.]*72)
            n.create_subscription.call_args.args[2](SimpleNamespace(data=json.dumps(packet)))
        with patch("lk_lidar_v2.inspect_ros.time.monotonic", lambda: clock[0]), patch(
                "lk_lidar_v2.inspect_ros.time.time_ns", lambda: round(clock[0]*1e9)):
            result = observe(node, spin, str, None, True, "/scan_raw", "/patrol/sectors", .49)
        self.assertEqual(result["received"], 5)
        self.assertEqual(result["issues"], [])
        node.create_publisher.assert_not_called()
        self.assertEqual(node.create_subscription.call_args.args[1], SCAN72)
