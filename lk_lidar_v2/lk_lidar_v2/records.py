"""Read one MentorPi format-2 recording without extracting or executing archive content."""
import argparse
import csv
import io
import json
import math
from pathlib import Path
from zipfile import BadZipFile, ZipFile


def distance_list(data, size):
    if not isinstance(data, list) or len(data) != size:
        raise ValueError(f"expected {size} distances")
    for d in data:
        if d is not None and (type(d) not in (int, float) or not math.isfinite(d)
                              or d < 0 or (size == 8 and d == 0)):
            raise ValueError("invalid distance")
    return data


def decode(row, fields):
    result = {}
    for converter, names in fields.items():
        for key in names.split():
            value = converter(row[key])
            if converter == float and not math.isfinite(value):
                raise ValueError(key)
            result[key] = value
    return result


def parse_csv(name, data):
    fields = {float: "time_s", int: "scan_id"}
    if name == "status":
        fields.update({int: "scan_id tick", str: "state reason reason_code key",
                       float: "time_s v_m_s w_rad_s vy_m_s scan_Hz loop_Hz"})
    elif name == "radar":
        fields[int] = "scan_id t_ns"
    elif name == "events":
        fields.update({int: "scan_id tick", str: "state reason event"})
    else:
        fields = {str: "state", float: "time_s x_m y_m yaw_rad"}
    reader = csv.DictReader(io.StringIO(data.replace("\r", "")), strict=True)
    if not reader.fieldnames or len(set(reader.fieldnames)) != len(reader.fieldnames):
        raise ValueError(f"{name}.csv 表头为空或重复")
    last = None
    for row in reader:
        try:
            if None in row or None in row.values():
                raise ValueError("字段数量不符")
            parsed = decode(row, fields)
            if name == "radar":
                for key, size in (("d_m_8", 8), ("bins_72", 72)):
                    parsed[key] = distance_list(json.loads(row[key]), size)
                if parsed["t_ns"] <= 0 or parsed["scan_id"] < 0:
                    raise ValueError("帧号或时间戳非法")
            if last is not None:
                if parsed["time_s"] < last["time_s"]:
                    raise ValueError("记录时间倒退")
                for key in ("tick", "t_ns", "scan_id"):
                    if key in parsed and (key != "scan_id" or name == "radar"):
                        if parsed[key] <= last[key]:
                            raise ValueError(f"{key} 未递增")
            last = parsed
            yield parsed
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"{name}.csv 第 {reader.line_num} 行 {exc}") from exc


def load_session(path, session=None):
    with ZipFile(path) as z:
        roots = [n[:-len("radar.csv")] for n in z.namelist()
                 if n.split("/")[-1] == "radar.csv"]
        if session is not None:
            roots = [s for s in roots if s.rstrip("/").split("/")[-1] == session]
        if len(roots) != 1:
            raise ValueError("请用 --session 指定唯一场次 " + ", ".join(roots))
        root = roots[0]

        def read(name):
            member = root + name
            if z.namelist().count(member) != 1:
                raise ValueError(f"缺少或重复 {member}")
            if z.getinfo(member).file_size > 64 * 1024**2:
                raise ValueError(f"{name} 超过单文件 64 MiB 限制")
            return z.read(member).decode("utf-8-sig")

        meta = json.loads(read("session.json"))
        if not isinstance(meta, dict) or meta.get("format") != 2:
            raise ValueError("需要 format 2 行驶记录")
        data = {k: list(parse_csv(k, read(k + ".csv")))
                for k in ("radar", "status", "events", "trajectory")}
    if not data["radar"] or not data["status"]:
        raise ValueError("没有雷达或状态记录")
    data["session"] = root.rstrip("/").split("/")[-1] or "records"
    return data


def main():
    from .diagnostics import export
    parser = argparse.ArgumentParser(description="独立复盘 MentorPi format 2 行驶记录")
    parser.add_argument("zip", type=Path)
    parser.add_argument("--session")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    try:
        result = export(load_session(args.zip, args.session), args.out)
    except (ValueError, OSError, OverflowError, csv.Error, BadZipFile, RuntimeError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2))
    print(args.out / "viewer.html")
    return int(bool(result["mismatches"] or result["unpaired_status"]))


if __name__ == "__main__":
    raise SystemExit(main())
