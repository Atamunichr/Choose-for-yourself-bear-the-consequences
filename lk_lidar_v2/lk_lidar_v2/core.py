"""单帧 LaserScan → 八方向最近距离。无 ROS 依赖，不维护帧间状态。"""

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass

DIRS = ("front", "front_left", "left", "rear_left",
        "rear", "rear_right", "right", "front_right")
Point = tuple[float, float]  # 车体角度（度）、原始距离（米）
_ANGLE_EPS = 1e-10  # 度，抵消弧度换算、加装配角和对 360 取余的舍入误差


@dataclass(frozen=True)
class Analysis:
    message: dict
    points: tuple[Point, ...]
    nearest: tuple[Point | None, ...]
    window_median_m: float | None
    window_count: int
    rejected: dict[str, int]


def _number(value, field: str, *, finite: bool = True) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{field} 必须是数值")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f"{field} 数值过大") from exc
    if finite and not math.isfinite(result):
        raise ValueError(f"{field} 必须有限")
    return result


def _timestamp(scan: Mapping) -> int:
    header = scan.get("header")
    stamp = header.get("stamp") if isinstance(header, Mapping) else None
    if not isinstance(stamp, Mapping):
        raise ValueError("缺少 header.stamp")
    sec, ns = stamp.get("sec"), stamp.get("nanosec")
    if type(sec) is not int or sec < 0:
        raise ValueError("header.stamp.sec 必须是非负整数")
    if type(ns) is not int or not 0 <= ns < 1_000_000_000:
        raise ValueError("header.stamp.nanosec 必须是 0 到 999999999 的整数")
    t_ns = sec * 1_000_000_000 + ns
    if not t_ns:
        raise ValueError("header.stamp 时间戳必须大于零")
    return t_ns


def _angles(scan: Mapping, count: int) -> tuple[float, float]:
    start = _number(scan.get("angle_min"), "angle_min")
    step = _number(scan.get("angle_increment"), "angle_increment")
    if step == 0:
        raise ValueError("angle_increment 不能为零")
    span = step * (count - 1)
    last = start + span
    if not all(math.isfinite(math.degrees(v)) for v in (start, last)):
        raise ValueError("扫描角度溢出")
    if "angle_max" in scan:
        end = _number(scan["angle_max"], "angle_max")
        # 驱动可能把上限写成末点或下一个采样位置。允许 float32 元数据误差，
        # 步长为负时，仍沿采样方向检查上限，避免悄悄接受明显截断的帧。
        tol = min(abs(step) / 4, 3e-7 * max(abs(start), abs(span), abs(end)))
        residual = (end - last) if step > 0 else (last - end)
        if not -tol <= residual <= abs(step) + tol:
            raise ValueError("angle_max 与 ranges 长度、起始角和步长不匹配")
    return start, step


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _median(values: list[float]) -> float | None:
    if not values:
        return None
    values.sort()
    low, high = values[(len(values) - 1) // 2], values[len(values) // 2]
    return low + (high - low) / 2  # 有效距离均为正，避免两个大数相加溢出


def _distance(point: Point | None) -> float | None:
    if point is None:
        return None
    # 对不足半毫米的有效近点保留原值，避免把它写成违反合同的 0。
    return round(point[1], 3) or point[1]


def analyze(scan: Mapping, scan_id: int, *, yaw_deg: float = 0.0,
            target_deg: float = 0.0, half_width_deg: float = 5.0) -> Analysis:
    """输入 header.stamp.{sec,nanosec}、angle_min、angle_increment（弧度）、
    range_min、range_max、ranges（米）。可选 angle_max、scan_time 和
    time_increment 会做一致性或非负检查。忽略亮度和坐标系名称。

    yaw_deg 为雷达零度相对车头的逆时针角。八区左闭右开，正前为
    [-22.5°, 22.5°)。目标窗口按车体角度计算，两端都包含。
    非有限、非正和超量程读数逐点计数。结构错误整帧抛出 ValueError。
    """
    if not isinstance(scan, Mapping):
        raise ValueError("scan 必须是映射")
    if type(scan_id) is not int or scan_id < 0:
        raise ValueError("scan_id 必须是非负整数")
    t_ns = _timestamp(scan)
    ranges = scan.get("ranges")
    if (not isinstance(ranges, Sequence)
            or isinstance(ranges, (str, bytes, bytearray)) or not ranges):
        raise ValueError("ranges 必须是非空数值序列")
    start, step = _angles(scan, len(ranges))
    for key in ("time_increment", "scan_time"):
        if key in scan and _number(scan[key], key) < 0:
            raise ValueError(f"{key} 不能为负")
    minimum = _number(scan.get("range_min"), "range_min")
    maximum = _number(scan.get("range_max"), "range_max")
    if not 0 <= minimum < maximum:
        raise ValueError("量程必须满足 0 ≤ range_min < range_max")
    yaw = _wrap(_number(yaw_deg, "yaw_deg"))
    target = _wrap(_number(target_deg, "target_deg"))
    width = _number(half_width_deg, "half_width_deg")
    if not 0 <= width <= 180:
        raise ValueError("half_width_deg 必须在 [0, 180] 内")

    rejected = dict(non_finite=0, non_positive=0, below_min=0, above_max=0)
    points: list[Point] = []
    nearest: list[Point | None] = [None] * len(DIRS)
    counts = [0] * len(DIRS)
    window = []
    for i, sample in enumerate(ranges):
        d = _number(sample, f"ranges[{i}]", finite=False)
        if not math.isfinite(d):
            rejected["non_finite"] += 1
        elif d <= 0:
            rejected["non_positive"] += 1
        elif d < minimum:
            rejected["below_min"] += 1
        elif d > maximum:
            rejected["above_max"] += 1
        else:
            angle = _wrap(math.degrees(start + i * step) + yaw)
            point = (angle, d)
            points.append(point)
            sector = math.floor((angle + 22.5 + _ANGLE_EPS) / 45) % len(DIRS)
            counts[sector] += 1
            current = nearest[sector]
            if current is None or d < current[1]:
                nearest[sector] = point
            if abs(_wrap(angle - target)) <= width + _ANGLE_EPS:
                window.append(d)

    message = {
        "scan_id": scan_id,
        "t_ns": t_ns,
        "dirs": list(DIRS),
        "d_m": [_distance(p) for p in nearest],
        "valid": [n > 0 for n in counts],
        "n": counts,
    }
    return Analysis(message, tuple(points), tuple(nearest), _median(window),
                    len(window), rejected)
