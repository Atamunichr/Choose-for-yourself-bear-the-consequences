"""Check adapter wiring against test doubles. No DDS transport or ROS installation."""
import json
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from lk_lidar_v2.node import LIVE, REPLAY, attach


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.qos = Mock(QoSProfile=SimpleNamespace)
        self.clock = Mock(Clock=SimpleNamespace)
        self.laser = Mock()
        modules = {
            "rcl_interfaces.msg": Mock(ParameterDescriptor=SimpleNamespace),
            "rclpy.clock": self.clock, "rclpy.qos": self.qos,
            "sensor_msgs.msg": self.laser, "std_msgs.msg": Mock(String=SimpleNamespace),
        }
        replace = patch.dict(sys.modules, modules)
        replace.start()
        self.addCleanup(replace.stop)
        self.params = {}
        self.remap = {}
        self.node = Mock()
        self.node.resolve_topic_name.side_effect = lambda t: self.remap.get(t, t)
        self.node.declare_parameter.side_effect = self.parameter

    def parameter(self, name, default, descriptor):
        self.assertTrue(descriptor.read_only)
        return SimpleNamespace(value=self.params.setdefault(name, default))

    def wire(self, source, target):
        self.node.create_subscription.return_value.topic_name = source
        self.node.create_publisher.return_value.topic_name = target
        attach(self.node)

    def test_default_qos_and_steady_watchdog(self):
        self.wire(*LIVE)
        self.assertEqual(self.params,
                         dict(replay=False, yaw_deg=0.0, max_age_ms=1000, timeout_ms=500))
        sub = self.node.create_subscription.call_args.args
        pub = self.node.create_publisher.call_args.args
        self.assertEqual(sub[:2], (self.laser.LaserScan, LIVE[0]))
        self.assertEqual(pub[:2], (SimpleNamespace, LIVE[1]))
        self.assertIs(sub[-1].reliability, self.qos.ReliabilityPolicy.BEST_EFFORT)
        self.assertIs(pub[-1].reliability, self.qos.ReliabilityPolicy.RELIABLE)
        for profile in (sub[-1], pub[-1]):
            self.assertIs(profile.durability, self.qos.DurabilityPolicy.VOLATILE)
            self.assertIs(profile.history, self.qos.HistoryPolicy.KEEP_LAST)
            self.assertEqual(profile.depth, 1)
        timer = self.node.create_timer.call_args
        self.assertIs(timer.kwargs["clock"].clock_type, self.clock.ClockType.STEADY_TIME)
        timer.args[1]()
        self.node.create_publisher.return_value.publish.assert_not_called()

    def test_replay_callback_and_duplicate(self):
        self.params["replay"] = True
        self.wire(*REPLAY)
        self.assertEqual(self.node.create_publisher.call_args.args[1], REPLAY[1])
        _, source, receive, _ = self.node.create_subscription.call_args.args
        self.assertEqual(source, REPLAY[0])
        scan = SimpleNamespace(
            header=SimpleNamespace(frame_id="laser", stamp=SimpleNamespace(sec=1, nanosec=2)),
            angle_min=0., angle_increment=0.1, angle_max=0., scan_time=0.1,
            time_increment=0.01, range_min=0.05, range_max=12., ranges=[0.202],
        )
        receive(scan)
        receive(scan)
        publish = self.node.create_publisher.return_value.publish
        publish.assert_called_once()
        msg = json.loads(publish.call_args.args[0].data)
        self.assertEqual(msg["t_ns"], 1_000_000_002)
        self.assertEqual(msg["d_m"], [0.202] + [None] * 7)

    def test_replay_to_live_remap_refused_before_creating_publisher(self):
        self.params["replay"] = True
        self.remap[REPLAY[1]] = LIVE[1]
        with self.assertRaises(ValueError):
            attach(self.node)
        self.node.create_publisher.assert_not_called()
        self.node.create_subscription.assert_not_called()


if __name__ == "__main__":
    unittest.main()
