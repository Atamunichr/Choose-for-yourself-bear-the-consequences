"""Causal diagnostics. No control output, interpolation, or mutation of scans."""
import math

from .quality import NEAR_M, near_evidence, sectors
from .records import distance_list


class History:
    def __init__(self, recovery=3, max_gap_ms=400):
        if type(recovery) is not int or recovery < 1 or not (0 < max_gap_ms < math.inf):
            raise ValueError("invalid history parameters")
        self.recovery = recovery
        self.max_gap_ns = max_gap_ms * 1e6
        self.last_id = self.stamp = self.previous = None
        self.streak = [0] * 72
        self.pending = set()

    def update(self, scan_id, t_ns, bins):
        if type(scan_id) is not int or scan_id < 0 or type(t_ns) is not int or t_ns <= 0:
            raise ValueError("invalid id or timestamp")
        bins = tuple(distance_list(list(bins), 72))
        reset = False
        if self.stamp is not None:
            if scan_id <= self.last_id or t_ns <= self.stamp:
                raise ValueError("帧号和时间戳必须递增")
            reset = scan_id != self.last_id + 1 or t_ns - self.stamp >= self.max_gap_ns
        if reset:
            self.streak = [0] * 72
            self.previous = None
            self.pending = set(range(72))
        near = list(near_evidence(bins, self.previous))
        suspects = {n["angle_deg"] % 360 // 5 for n in near if n["suspect"]}
        labels = []
        for i, d in enumerate(bins):
            # Negative = consecutive missing, positive = consecutive measured, zero = blind.
            if d is None:
                self.streak[i] = min(0, self.streak[i]) - 1
                self.pending.add(i)
                label = "missing" if self.streak[i] > -3 else "persistent"
            elif d == 0:
                self.streak[i] = 0
                self.pending.add(i)
                label = "blind"
            else:
                self.streak[i] = max(0, self.streak[i]) + 1
                if self.streak[i] >= self.recovery:
                    self.pending.discard(i)
                if d <= NEAR_M:
                    label = "suspect" if i in suspects else "near"
                else:
                    label = "recovering" if i in self.pending else "observed"
            labels.append(label)
        self.last_id, self.stamp, self.previous = scan_id, t_ns, bins
        return dict(scan_id=scan_id, t_ns=t_ns, reset=reset, states=labels,
                    streak=self.streak.copy(), near=near, sectors=list(sectors(bins)))


def compare_release(status, frames=3):
    """Offline only. Bridge short releases in uninterrupted forward driving segments."""
    if type(frames) is not int or frames < 1:
        raise ValueError("frames must be positive")
    runs = 0
    extra = 0.
    marked = []
    last_scope = last_id = None
    good = frames
    for j, q in enumerate(status):
        scope = (q["state"], q["key"])
        sid = q["scan_id"]
        forward = (q["v_m_s"] > 0 and q["reason_code"] in ("drive", "gap_crawl"))
        if scope != last_scope or not forward:
            good = frames
        if forward and q["reason_code"] == "gap_crawl":
            runs += int(good >= frames)
            good = 0
        elif forward and good < frames:
            if sid != last_id:
                good = good + 1 if sid == last_id + 1 else 1
            if good < frames and j + 1 < len(status):
                extra += status[j+1]["time_s"] - q["time_s"]
        marked.append(good < frames)
        last_scope, last_id = scope, sid
    return dict(frames=frames, runs=runs, extra_s=round(extra, 3), marked=marked)
