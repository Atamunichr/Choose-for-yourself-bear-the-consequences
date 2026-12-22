"""Join field records, preserve source measurements, and export a self-contained viewer."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from statistics import median

from .quality import angle
from .history import History, compare_release


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(",", ":"))


def table(path, header, rows):
    with path.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header.split())
        writer.writerows(rows)


def build(data, folder):
    radar, status = data["radar"], data["status"]
    history = History()
    summary = dict(session=data["session"], scans=len(radar), status=len(status),
                   events=len(data["events"]), trajectory=len(data["trajectory"]),
                   duration_s=status[-1]["time_s"]-status[0]["time_s"],
                   scan_hz_median=median(q["scan_Hz"] for q in status),
                   loop_hz_median=median(q["loop_Hz"] for q in status),
                   skipped_ids=0, max_gap_ms=None, near_frames=0, suspect_frames=0,
                   blind_sectors=0, mismatches=0, unpaired_status=0, front_far10=0)
    angles = [dict(deg=angle(i), missing=0, longest=0, near=0, suspect=0, far10=0)
              for i in range(72)]
    frames, near_rows, differences = {}, [], []
    last = None
    with (folder/"quality.jsonl").open("x", encoding="utf8") as log:
        for q in radar:
            sid, stamp, b = q["scan_id"], q["t_ns"], q["bins_72"]
            a = history.update(sid, stamp, b)
            if last:
                summary["skipped_ids"] += sid - last["scan_id"] - 1
                diff = (stamp - last["t_ns"]) / 1e6
                summary["max_gap_ms"] = max(diff, summary["max_gap_ms"] or 0)
            last = q
            for i, (d, stats) in enumerate(zip(q["d_m_8"], a["sectors"])):
                if stats["blind"]:
                    summary["blind_sectors"] += 1
                elif d != stats["minimum"]:
                    differences.append([sid, angle(i*9), d, stats["minimum"]])
            for j, d in enumerate(b):
                info = angles[j]
                info["missing"] += int(d is None)
                info["longest"] = max(info["longest"], -a["streak"][j])
                info["far10"] += int(d is not None and d >= 10)
            summary["front_far10"] += int(b[0] is not None and b[0] >= 10)
            summary["near_frames"] += int(bool(a["near"]))
            summary["suspect_frames"] += int(any(x["suspect"] for x in a["near"]))
            near = []
            for hit in a["near"]:
                deg = hit["angle_deg"]
                info = angles[deg % 360 // 5]
                info["near"] += 1
                info["suspect"] += int(hit["suspect"])
                near_rows.append([q["time_s"], sid, stamp, deg, hit["distance"],
                                  hit["previous"], *hit["sides"], hit["jump"], hit["isolated"],
                                  hit["suspect"], hit["blind"]])
                near.append([deg, hit["distance"], hit["suspect"]])
            print(encode(dict(a, time_s=q["time_s"], bins_72=b, d_m_8=q["d_m_8"])), file=log)
            recovering = [i for i, s in enumerate(a["states"]) if s == "recovering"]
            frames[sid] = [str(stamp), b, q["d_m_8"], a["streak"], near, a["reset"], recovering]
    summary["mismatches"] = len(differences)
    table(folder/"differences.csv", "scan_id deg recorded_m computed_m", differences)
    table(folder/"near.csv", "time_s scan_id t_ns deg d_m previous_m lower_angle_m higher_angle_m "
          "jump isolated suspect blind", near_rows)
    table(folder/"angles.csv", "deg missing longest_missing_frames near suspect far10",
          [list(item.values()) for item in angles])

    tests = [compare_release(status, n) for n in (1, 2, 3, 4)]
    masks = [x.pop("marked") for x in tests]
    summary["comparison"] = tests
    samples = []
    for j, q in enumerate(status):
        summary["unpaired_status"] += int(q["scan_id"] not in frames)
        samples.append([q[k] for k in ("time_s", "scan_id", "state", "reason", "v_m_s",
                                        "w_rad_s", "key", "reason_code", "vy_m_s", "tick")]
                       + [sum(1 << i for i, mask in enumerate(masks) if mask[j])])
    table(folder/"comparison.csv", "time_s tick scan_id v_m_s w_rad_s hold_1 hold_2 hold_3 hold_4",
          ([q["time_s"], q["tick"], q["scan_id"], q["v_m_s"], q["w_rad_s"],
            *(int(mask[j]) for mask in masks)] for j, q in enumerate(status)))
    payload = dict(summary=summary, frames=frames, samples=samples, angles=angles,
                   events=data["events"], trajectory=data["trajectory"])
    template = Path(__file__).with_name("records_viewer.html").read_text("utf8")
    (folder/"viewer.html").write_text(template.replace("__LK_DATA__", encode(payload).replace(
        "<", r"\u003c")), encoding="utf8")
    (folder/"summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2,
                                                 allow_nan=False) + "\n", encoding="utf8")
    return summary


def export(data, dest):
    dest = Path(dest)
    if dest.exists() or dest.is_symlink():
        raise FileExistsError(f"请选择新目录，已有 {dest}")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(prefix=".records-", dir=dest.parent) as run:
        stage = Path(run) / "report"
        stage.mkdir()
        result = build(data, stage)
        stage.rename(dest)
    return result
