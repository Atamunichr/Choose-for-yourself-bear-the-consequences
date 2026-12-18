"""Convert complete ROS 2 echo captures to the team's JSONL and a local viewer."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from .calibration import window_stats
from .core import analyze


class Loader(getattr(yaml, "CSafeLoader", yaml.SafeLoader)):
    """Refuse duplicate YAML keys instead of silently replacing a scan."""

    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("duplicate YAML field; check frame separators")
        return result


def frames(path):
    with path.open(encoding="utf-8-sig") as handle:
        for item in yaml.load_all(handle, Loader=Loader):
            if item is None:  # ros2 topic echo ends with a separator
                continue
            if not isinstance(item, dict):
                raise ValueError("expected LaserScan YAML mapping")
            yield item


def encode(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False)


def verify(line, actual):
    if not line:
        raise ValueError("reference ends before input")
    ref = json.loads(line)
    if not isinstance(ref, dict):
        raise ValueError("invalid reference record")
    changes = [k for k in sorted(ref.keys() | actual.keys())
               if k not in ref or k not in actual or encode(ref[k]) != encode(actual[k])]
    if changes:
        raise ValueError("reference mismatch: " + ", ".join(changes))


def render(dest, preview, summary):
    template = Path(__file__).with_name("viewer.html").read_text(encoding="utf-8")
    payload = encode(dict(frames=preview, summary=summary)).replace("<", r"\u003c")
    (dest / "viewer.html").write_text(
        template.replace("__SCAN_DATA__", payload), encoding="utf-8")


def convert(paths, dest, *, yaw=0., target=0., width=5., truth=None,
            expect=None, preview_limit=100):
    """Stage the entire run beside dest so a rejected frame cannot leave a partial export."""
    if dest.exists() or dest.is_symlink():
        raise FileExistsError(f"choose a new output directory: {dest}")
    if not 0 <= preview_limit <= 500:
        raise ValueError("preview must be between 0 and 500")
    if not paths:
        raise ValueError("no input")
    summary = dict(yaw_deg=yaw, target_deg=target, half_width_deg=width,
                   reference_matched=expect is not None, recordings=[])
    count = last = 0
    preview = []
    dest.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=dest.parent, prefix=".lk-") as temp:
        stage = Path(temp) / "artifacts"
        stage.mkdir()
        with ExitStack() as stack:
            ref = stack.enter_context(expect.open(encoding="utf-8-sig")) if expect else None
            sectors = stack.enter_context((stage / "sectors.jsonl").open(
                "x", encoding="utf-8", newline="\n"))
            diag = stack.enter_context((stage / "diagnostics.jsonl").open(
                "x", encoding="utf-8", newline="\n"))
            for path in paths:
                mids = []
                try:
                    for scan in frames(path):
                        count += 1
                        data = analyze(scan, count, yaw_deg=yaw, target_deg=target,
                                       half_width_deg=width)
                        frame_id = scan["header"].get("frame_id", "")
                        if not isinstance(frame_id, str):
                            raise ValueError("frame_id must be a string")
                        msg = data.message
                        if msg["t_ns"] <= last:
                            raise ValueError("timestamp must increase; check file order")
                        last = msg["t_ns"]
                        if ref is not None:
                            verify(ref.readline(), msg)
                        mids.append(data.window_median_m)
                        record = dict(scan_id=count, file=path.name, frame=len(mids),
                                      t_ns=last, frame_id=frame_id,
                                      rejected=data.rejected, nearest=data.nearest,
                                      window_m=data.window_median_m, window_n=data.window_count)
                        print(encode(msg), file=sectors)
                        print(encode(record), file=diag)
                        if count <= preview_limit:
                            # JavaScript cannot represent a 19-digit ns timestamp as Number.
                            preview.append(dict(record, t_ns=str(last), n=msg["n"],
                                                points=data.points, d=msg["d_m"]))
                    stats = window_stats(mids, truth)
                    summary["recordings"].append(dict(file=path.name, **stats))
                except (ValueError, yaml.YAMLError) as error:
                    raise ValueError(f"{path} frame {len(mids)+1}: {error}") from error
            if ref is not None and any(line.strip() for line in ref):
                raise ValueError("reference has extra frames")
        summary.update(frames=count, preview_frames=len(preview))
        (stage / "summary.json").write_text(encode(summary) + "\n", encoding="utf-8")
        if preview:
            render(stage, preview, summary)
        stage.rename(dest)
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("paths", type=Path, nargs="+", help="ordered complete echo YAML files")
    p.add_argument("--out", required=True, type=Path, help="new output directory")
    p.add_argument("--expect", type=Path, help="reference sectors.jsonl")
    p.add_argument("--yaw", type=float, default=0., help="mounting offset in degrees")
    p.add_argument("--target", type=float, default=0., help="known bearing in degrees")
    p.add_argument("--width", type=float, default=5., help="window half-width in degrees")
    p.add_argument("--truth", type=float, help="measured reference distance in metres")
    p.add_argument("--preview", type=int, default=100, dest="preview_limit",
                   help="first N frames for HTML, 0 disables it")
    args = vars(p.parse_args())
    dest = args.pop("out")
    try:
        summary = convert(dest=dest, **args)
    except (ValueError, OSError) as error:
        p.error(str(error))
    print(encode(summary))


if __name__ == "__main__":
    main()
