"""Static calibration only. These estimates must never change live sector minima."""
import argparse
import json
import math
from statistics import median, pstdev


def window_stats(values, truth_m=None):
    """One target pose per recording. Give every observed frame equal weight."""
    measured = [m for m in values if m is not None]
    if truth_m is not None and (not math.isfinite(truth_m) or truth_m <= 0):
        raise ValueError("truth must be a finite positive distance in metres")
    if not values:
        raise ValueError("empty recording")
    result = dict(frames=len(values), observed=len(measured),
                  coverage=len(measured) / len(values), truth_m=truth_m,
                  median_m=None, std_m=None, abs_bias_m=None, mae_m=None)
    if measured:
        mid = median(measured)
        result.update(median_m=mid, std_m=pstdev(measured) if len(measured) >= 2 else None)
        if truth_m is not None:
            result.update(abs_bias_m=abs(mid - truth_m),
                          mae_m=math.fsum(abs(v - truth_m) for v in measured) / len(measured))
    return result


def wrap(deg):
    return (deg + 180) % 360 - 180


def alignment(pairs, tolerance=5.0):
    """Median angular correction relative to a circular medoid, with hold flags."""
    if not math.isfinite(tolerance) or not 0 < tolerance < 45:
        raise ValueError("use a check tolerance between 0 and 45 degrees")
    if len(pairs) < 3 or not all(math.isfinite(a) and abs(a) <= 360
                                 for pair in pairs for a in pair):
        raise ValueError("provide >=3 (known, observed) angle pairs within +/-360 degrees")
    if len({int((a + 22.5) % 360 // 45) for a, _ in pairs}) < 3:
        raise ValueError("use at least three different target sectors")
    offsets = [wrap(a - b) for a, b in pairs]
    anchor = min(offsets, key=lambda x: sum(abs(wrap(y - x)) for y in offsets))
    yaw = wrap(anchor + median(wrap(x - anchor) for x in offsets))
    residuals = [wrap(x - yaw) for x in offsets]
    worst = max(map(abs, residuals))
    return dict(yaw_deg=yaw if worst <= tolerance else None, max_error_deg=worst,
                residuals_deg=residuals, tolerance_deg=tolerance,
                status="consistent" if worst <= tolerance else "check_direction_and_outliers")


def main():
    p = argparse.ArgumentParser(description="Estimate yaw using known and observed bearings")
    p.add_argument("--pair", action="append", nargs=2, type=float, required=True,
                   metavar=("KNOWN", "OBSERVED"))
    p.add_argument("--tolerance", type=float, default=5.)
    args = p.parse_args()
    try:
        report = alignment(args.pair, args.tolerance)
    except ValueError as error:
        p.error(str(error))
    print(json.dumps(report, allow_nan=False, indent=2))
    return 0 if report["yaw_deg"] is not None else 1


if __name__ == "__main__":
    raise SystemExit(main())
