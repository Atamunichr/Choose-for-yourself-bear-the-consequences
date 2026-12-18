import argparse
import json
import statistics
import sys
from pathlib import Path

import yaml

from .core import measure


def frames(path):
    with open(path, encoding="utf-8-sig") as f:
        for frame in yaml.safe_load_all(f):
            if frame is not None:
                yield frame


def plot(points, nearest, filename, yaw, target):
    import matplotlib.pyplot as plt
    from math import radians
    fig, ax = plt.subplots(subplot_kw={"projection": "polar"})
    ax.set_theta_zero_location("N")
    ax.scatter([radians(a) for r, a in points], [r for r, a in points], s=6)
    for i, p in enumerate(nearest):
        ax.axvline(radians(i*45-22.5), color="grey", lw=.6)
        if p:
            ax.scatter(radians(p[1]), p[0], color="red", s=24)
    ax.axvspan(radians(target-5), radians(target+5), alpha=.15, color="green")
    ax.set_title(f"Front up | metres | yaw {yaw} deg", pad=20)
    with open(filename, "xb") as out:
        fig.savefig(out, format="png", dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("files", nargs="+")
    parser.add_argument("--yaw", type=float, default=0)
    parser.add_argument("--target", type=float, default=0)
    parser.add_argument("--truth", type=float)
    parser.add_argument("--plot", help="PNG prefix")
    args = parser.parse_args()
    values = []
    last = count = 0
    for path in args.files:
        for scan in frames(path):
            count += 1
            msg, nearest, points, mid = measure(scan, count, args.yaw, args.target)
            if msg["t_ns"] <= last:
                raise ValueError("non-increasing timestamp")
            last = msg["t_ns"]
            print(json.dumps(msg, allow_nan=False))
            if mid is not None:
                values.append(mid)
            angles = [round(p[1], 2) if p else None for p in nearest]
            print(f"{count} nearest_deg={angles} window_m={mid}", file=sys.stderr)
            if args.plot:
                plot(points, nearest, f"{args.plot}-{count}.png", args.yaw, args.target)
    if not count:
        parser.error("no frames")
    print(f"window frames={len(values)}/{count}", file=sys.stderr)
    if values:
        m = statistics.median(values)
        print(f"median_m={m:.4f} std_m={statistics.pstdev(values):.4f}", file=sys.stderr)
        if args.truth is not None:
            print(f"absolute_error_m={abs(m-args.truth):.4f}", file=sys.stderr)


if __name__ == "__main__":
    main()
