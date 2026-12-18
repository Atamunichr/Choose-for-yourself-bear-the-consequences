import math
from statistics import median

DIRS = "front front_left left rear_left rear rear_right right front_right".split()


def measure(scan, seq, yaw=0., target=0.):
    stamp = scan["header"]["stamp"]
    sec, ns = stamp["sec"], stamp["nanosec"]
    if type(sec) != int or type(ns) != int or not 0 <= ns < 10**9:
        raise ValueError("invalid stamp")
    t = sec * 10**9 + ns
    start, step = scan["angle_min"], scan["angle_increment"]
    lo, hi = scan["range_min"], scan["range_max"]
    if (t <= 0 or not all(map(math.isfinite, (start, step, lo, hi, yaw, target)))
            or not 0 <= lo < hi or not step or not len(scan["ranges"])):
        raise ValueError("bad scan metadata or empty scan")
    bins = [[] for _ in DIRS]
    points, window = [], []
    for i, r in enumerate(scan["ranges"]):
        if not (math.isfinite(r) and r > 0 and lo <= r <= hi):
            continue
        a = (math.degrees(start + i * step) + yaw + 180) % 360 - 180
        k = int(round((a + 22.5) / 45, 12) // 1) % 8
        bins[k].append((r, a))
        points.append((r, a))
        if abs((a - target + 180) % 360 - 180) <= 5:
            window.append(r)
    nearest = [min(b) if b else None for b in bins]
    msg = dict(scan_id=seq, t_ns=t, dirs=DIRS,
               d_m=[max(.001, round(p[0], 3)) if p else None for p in nearest],
               valid=list(map(bool, bins)), n=list(map(len, bins)))
    return msg, nearest, points, median(window) if window else None


class Stream:
    def __init__(self, now):
        self.start = self.last = now
        self.stamp = self.seq = self.received = self.valid = 0
        self.longest = 0.

    def accept(self, scan, now, yaw=0., clock_ns=None, max_age_ns=10**9):
        self.received += 1
        msg = measure(scan, self.seq + 1, yaw)[0]
        if msg["t_ns"] <= self.stamp:
            raise ValueError("duplicate or reversed stamp")
        if clock_ns is not None and abs(clock_ns - msg["t_ns"]) > max_age_ns:
            raise ValueError("stale scan or clock mismatch")
        self.longest = max(self.longest, now - self.last)
        self.last, self.stamp = now, msg["t_ns"]
        self.seq += 1
        self.valid += int(any(msg["valid"]))
        return msg

    def stats(self, now):
        dt = max(now - self.start, 1e-9)
        gap = now - self.last
        return dict(input_hz=round(self.received/dt, 2), valid_hz=round(self.valid/dt, 2),
                    gap_s=round(gap, 3), max_gap_s=round(max(self.longest, gap), 3),
                    rejected=self.received-self.seq, all_missing=self.seq-self.valid)
