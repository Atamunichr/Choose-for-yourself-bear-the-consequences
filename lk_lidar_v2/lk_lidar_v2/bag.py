"""Read a rosbag2 recording locally and reconcile the two streams by acquisition time."""
import argparse
import json
from collections import Counter
from pathlib import Path
from statistics import median

from .core import analyze
from .node import LIVE, as_scan

SCAN = "sensor_msgs/msg/LaserScan"
STRING = "std_msgs/msg/String"


def records(path, source, output):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    store = get_typestore(Stores.ROS2_HUMBLE)
    if source == output:
        raise ValueError("输入和输出话题不能相同")
    with Reader(path) as reader:
        selected = []
        for topic, expected in ((source, SCAN), (output, STRING)):
            found = [c for c in reader.connections if c.topic == topic]
            if len(found) != 1 or found[0].msgtype != expected:
                raise ValueError(f"录包需含唯一的 {topic} ({expected})")
            selected.extend(found)
        for c, when, raw in reader.messages(connections=selected):
            item = store.deserialize_cdr(raw, c.msgtype)
            if c.msgtype == SCAN:
                scan = as_scan(item)
                scan["ranges"] = item.ranges.tolist()
                yield "raw", when, scan
            else:
                yield "output", when, item.data


def timing(times):
    if len(times) < 2:
        return dict(count=len(times), hz=None, max_gap_ms=None)
    duration = times[-1] - times[0]
    return dict(count=len(times),
                hz=round((len(times)-1)*1e9/duration, 3) if duration > 0 else None,
                max_gap_ms=max(b-a for a, b in zip(times, times[1:])) / 1e6)


def unique_fields(pairs):
    obj = dict(pairs)
    if len(pairs) != len(obj):
        raise ValueError("重复 JSON 字段")
    return obj


def audit(events, yaw=0.0):
    """Keep only compact sector messages. Recorder time differences can be negative."""
    raw, output = {}, {}
    times = {"raw": [], "output": []}
    counts = Counter()
    examples = []
    prev_id = prev_stamp = None

    def issue(kind, **details):
        counts[kind] += 1
        if len(examples) < 20:
            examples.append(dict(issue=kind, **details))

    for side, when, data in events:
        times[side].append(when)
        try:
            if side == "raw":
                msg = analyze(data, 0, yaw_deg=yaw).message
                stamp = msg["t_ns"]
                target = raw
            else:
                msg = json.loads(data, object_pairs_hook=unique_fields)
                if not isinstance(msg, dict):
                    raise ValueError("应为 JSON 对象")
                stamp, scan_id = msg.get("t_ns"), msg.get("scan_id")
                if type(stamp) is not int or stamp <= 0 or type(scan_id) is not int or scan_id < 0:
                    raise ValueError("t_ns 或 scan_id 非法")
                if prev_id is not None and scan_id != prev_id + 1:
                    issue("id_jump", t_ns=stamp, previous=prev_id, actual=scan_id)
                if prev_stamp is not None and stamp < prev_stamp:
                    issue("output_backwards", t_ns=stamp)
                prev_id, prev_stamp, target = scan_id, stamp, output
            if stamp in target:
                issue("duplicate_" + side, t_ns=stamp)
            else:
                target[stamp] = (when, msg)
        except (ValueError, OverflowError) as error:
            issue("invalid_" + side, recorded_ns=when, detail=str(error)[:160])

    for side, clock in times.items():
        if not clock:
            issue("empty_" + side)
    offsets = []
    equal = 0
    for stamp in sorted(raw.keys() | output.keys()):
        if stamp not in output:
            issue("raw_only", t_ns=stamp)
        elif stamp not in raw:
            issue("output_only", t_ns=stamp)
        else:
            tr, expected = raw[stamp]
            to, actual = output[stamp]
            offsets.append(to - tr)
            # A recording may start in the middle of a node session.
            expected["scan_id"] = actual["scan_id"]
            diff = [key for key in sorted(expected.keys() | actual.keys())
                    if key not in actual or key not in expected or
                    json.dumps(expected[key]) != json.dumps(actual[key])]
            if diff:
                issue("different", t_ns=stamp, fields=diff)
            else:
                equal += 1
    return dict(ok=not counts, yaw_deg=yaw,
                raw=timing(times["raw"]), output=timing(times["output"]),
                paired=len(offsets), identical=equal,
                recorder_delta_ms=dict(min=min(offsets)/1e6, median=median(offsets)/1e6,
                                       max=max(offsets)/1e6) if offsets else None,
                issues=dict(counts), first_issues=examples)


def main():
    p = argparse.ArgumentParser(description="在电脑上核对原始雷达与八区录包，全程不发布 ROS 消息")
    p.add_argument("path", type=Path, help="包含 metadata.yaml 的录包目录")
    p.add_argument("--source", default=LIVE[0])
    p.add_argument("--output", default=LIVE[1])
    p.add_argument("--yaw", type=float, default=0.0)
    p.add_argument("--out", type=Path, help="可选，写入新 JSON 文件")
    args = p.parse_args()
    try:
        report = audit(records(args.path, args.source, args.output), args.yaw)
        text = json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2)
        if args.out:
            with args.out.open("x", encoding="utf-8") as handle:
                print(text, file=handle)
    except ImportError as error:
        p.error(f"请按 README 准备可选依赖 rosbags==0.10.11 ({error})")
    except Exception as error:
        p.error(str(error))
    print(text)
    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
