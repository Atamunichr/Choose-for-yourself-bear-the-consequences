"""ROS 2 Humble adapter. The processing and watchdog code can run without ROS."""
from .stream import ScanStream

LIVE = ("/scan_raw", "/patrol/sectors")
REPLAY = ("/lk_replay/raw", "/lk_replay/sectors")


def as_scan(msg):
    """Keep the original stamp and ranges. No replacement timestamp or intensity data."""
    stamp = msg.header.stamp
    return {
        "header": {"stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec},
                   "frame_id": msg.header.frame_id},
        "angle_min": msg.angle_min, "angle_max": msg.angle_max,
        "angle_increment": msg.angle_increment,
        "time_increment": msg.time_increment, "scan_time": msg.scan_time,
        "range_min": msg.range_min, "range_max": msg.range_max, "ranges": msg.ranges,
    }


def check_topics(replay, source, output):
    if replay and (source, output) != REPLAY:
        raise ValueError(f"回放模式禁止改写话题，必须使用 {REPLAY}")
    if not replay and (source in REPLAY or output in REPLAY):
        raise ValueError("在线模式不能使用回放话题")
    if source == output:
        raise ValueError("输入和输出话题不能相同")


def attach(node):
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    def param(name, default):
        descriptor = ParameterDescriptor(read_only=True)
        return node.declare_parameter(name, default, descriptor).value

    def qos(reliability):
        return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                          reliability=reliability, durability=DurabilityPolicy.VOLATILE)

    def report(level, text):
        # rclpy tracks the severity per source location.
        if level == "warning":
            node.get_logger().warning(text)
        else:
            node.get_logger().info(text)

    replay = param("replay", False)
    timeout_ms = param("timeout_ms", 500)
    stream = ScanStream(
        lambda text: publisher.publish(String(data=text)), report,
        yaw_deg=param("yaw_deg", 0.0), max_age_ms=param("max_age_ms", 1000),
        timeout_ms=timeout_ms, replay=replay,
    )
    source, output = REPLAY if replay else LIVE
    check_topics(replay, node.resolve_topic_name(source), node.resolve_topic_name(output))
    publisher = node.create_publisher(String, output, qos(ReliabilityPolicy.RELIABLE))
    subscription = node.create_subscription(
        LaserScan, source, lambda msg: stream.receive(as_scan(msg)),
        qos(ReliabilityPolicy.BEST_EFFORT),
    )
    check_topics(replay, subscription.topic_name, publisher.topic_name)
    # The timer must keep running if /clock pauses or has not started yet.
    node.create_timer(min(0.05, timeout_ms / 2000), stream.poll,
                      clock=Clock(clock_type=ClockType.STEADY_TIME))
    report("info", f"replay={replay} {subscription.topic_name} -> {publisher.topic_name} "
           f"yaw_deg={stream.yaw_deg} max_age_ms={stream.max_age_ns // 1_000_000} "
           f"timeout_ms={timeout_ms}")


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = None
    try:
        node = rclpy.create_node("lk_lidar_v2")
        attach(node)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
