"""Observe an existing ROS graph for a bounded interval. Never start a driver or publish commands."""
import argparse
import json
import os
import time

from .history import History
from .core import analyze
from .node import as_scan
from .records import distance_list

CMD = "/controller/cmd_vel"
OTHER = "/cmd_vel"
MOTOR = "/ros_robot_controller/set_motor"
SCAN72 = "/patrol/scan72"
STATUS = "/patrol/status"
TEAM = (SCAN72, STATUS, "/patrol/keys", "/patrol/auto", "/patrol/debug_cmd")
LASER = "sensor_msgs/msg/LaserScan"
STRING = "std_msgs/msg/String"


def graph_issues(graph, scan, sectors, active):
    """The live profile expects a V1.1 integration already running, possibly in dry run."""
    issues = []
    for topic, pubs in graph.items():
        names = [p.node_name for p in pubs]
        if len(pubs) > 1:
            issues.append(f"{topic} 多个发布者 {names}")
        if topic == scan and (len(pubs) != 1 or pubs[0].topic_type != LASER):
            issues.append(f"{topic} 需要唯一的 LaserScan 数据源")
        if topic == MOTOR and names != ["odom_publisher"]:
            issues.append(f"{topic} 核对底盘电机发布者 {names}")
        if topic == OTHER and pubs:
            issues.append(f"{topic} 存在其他控车入口 {names}")
        if topic == CMD and pubs and (not active or names != ["patrol_actuator"]):
            issues.append(f"{CMD} 控车发布者 {names}")
        if topic in (*TEAM, sectors):
            if not active and pubs:
                issues.append(f"{topic} 已有程序运行 {names}")
            if active and pubs and names != ["patrol_supervisor"]:
                issues.append(f"{topic} 需核对整合版发布者 {names}")
            if active and topic in (SCAN72, sectors, STATUS) and (
                    len(pubs) != 1 or pubs[0].topic_type != STRING):
                issues.append(f"{topic} 需核对团队 String 接口")
    return issues


def scan72(text):
    packet = json.loads(text)
    if not isinstance(packet, dict) or packet.get("version") != 2:
        raise ValueError("scan72 版本错误")
    return packet["scan_id"], packet["t_ns"], distance_list(packet["bins"], 72)


def summary(samples, invalid, max_age, max_arrival_gap):
    issues = []
    if len(samples) < 2:
        issues.append("有效扫描不足两帧")
    if invalid:
        issues.append(f"异常扫描 {invalid} 帧")
    if max_age >= 400 or max_arrival_gap >= 400:
        issues.append("帧龄或接收间隔达到 400 ms，请核对时钟和数据源")
    hz = None
    if len(samples) > 1 and samples[-1] > samples[0]:
        hz = round((len(samples)-1)/(samples[-1]-samples[0]), 2)
        if hz < 5:
            issues.append("观测频率低于 5 Hz，请核对输入")
    return dict(received=len(samples), invalid=invalid, hz=hz, max_age_ms=round(max_age, 2),
                max_gap_ms=round(max_arrival_gap, 2), issues=issues)


def observe(node, spin, message_type, qos, active, scan, sectors, seconds):
    source = SCAN72 if active else scan
    samples, issues = [], []
    last_stamp = last_number = None
    invalid = near = suspect = 0
    max_age = max_gap = 0.
    history = History()

    def receive(msg):
        nonlocal last_stamp, last_number, invalid, max_age, max_gap, near, suspect
        now = time.monotonic()
        try:
            if active:
                number, stamp, bins = scan72(msg.data)
                if type(stamp) is not int or stamp <= 0 or all(x is None for x in bins):
                    raise ValueError("全缺测或时间戳无效")
            else:
                a = analyze(as_scan(msg), len(samples))
                stamp = a.message["t_ns"]
                if not a.points:
                    raise ValueError("无有效距离")
            age = (time.time_ns()-stamp)/1e6
            if age < -50 or (last_stamp is not None and stamp <= last_stamp):
                raise ValueError("采集时间超前、重复或倒退")
            if active:
                report = history.update(number, stamp, bins)
                if last_number is not None and number != last_number + 1:
                    if "监测端收到不连续帧号" not in issues:
                        issues.append("监测端收到不连续帧号")
                last_number = number
                if report["near"]:
                    near += 1
                    suspect += int(any(h["suspect"] for h in report["near"]))
                    print(json.dumps(dict(scan_id=number, t_ns=stamp, near=report["near"])))
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            if not invalid:
                print("首个异常", exc)
            invalid += 1
            return
        last_stamp = stamp
        max_age = max(max_age, age)
        if samples:
            max_gap = max(max_gap, (now-samples[-1])*1000)
        samples.append(now)

    node.create_subscription(message_type, source, receive, qos)
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        spin(node, timeout_sec=0.05)
    if samples:
        max_gap = max(max_gap, (time.monotonic()-samples[-1])*1000)
    graph = {topic: node.get_publishers_info_by_topic(topic)
             for topic in (scan, CMD, OTHER, MOTOR, sectors, *TEAM)}
    issues.extend(graph_issues(graph, scan, sectors, active))
    if not any(s.node_name == "odom_publisher" for s in node.get_subscriptions_info_by_topic(CMD)):
        issues.append("未发现 odom_publisher 订阅底盘速度")
    result = summary(samples, invalid, max_age, max_gap)
    result.update(source=source, publishers={k: [p.node_name for p in v] for k, v in graph.items()})
    if active:
        result.update(near_frames=near, suspect_frames=suspect)
    result["issues"].extend(issues)
    return result


def main():
    p = argparse.ArgumentParser(description="仅观测话题与数据，不启停节点或控制底盘")
    p.add_argument("mode", choices=["preflight", "monitor"])
    p.add_argument("--seconds", type=float, default=6.)
    p.add_argument("--scan", default=os.getenv("LK_SCAN_TOPIC", "/scan_raw"))
    p.add_argument("--sectors", default=os.getenv("LK_SECTORS_TOPIC", "/patrol/sectors"))
    args = p.parse_args()
    if not 3 <= args.seconds <= 600:
        p.error("观测时间须为 3 到 600 秒")
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
    except ImportError:
        p.error("请在 ROS 2 容器中加载环境")
    active = args.mode == "monitor"
    rclpy.init(args=[])
    node = rclpy.create_node("lk_inspect_" + str(os.getpid()), enable_rosout=False)
    try:
        out = observe(node, rclpy.spin_once, String if active else LaserScan, qos_profile_sensor_data,
                      active, args.scan, args.sectors, args.seconds)
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return int(bool(out["issues"]))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
