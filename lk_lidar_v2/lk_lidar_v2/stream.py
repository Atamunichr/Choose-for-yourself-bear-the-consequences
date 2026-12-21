"""Single-threaded scan gate. Only the acquisition-age check uses wall time."""
import json
import math
import time
from collections import Counter

from .core import analyze


class ScanStream:
    """One instance per publisher. Call receive() and poll() serially.

    publish(text) must return after submitting one String, or raise on failure.
    report(level, text) receives diagnostics, never sectors or synthetic scans.
    """

    def __init__(self, publish, report, *, yaw_deg=0.0, max_age_ms=1000,
                 timeout_ms=500, replay=False, wall_ns=time.time_ns,
                 steady_ns=time.monotonic_ns):
        if type(yaw_deg) not in (int, float) or not math.isfinite(yaw_deg):
            raise ValueError("yaw_deg 必须为有限角度")
        for key, value in (("max_age_ms", max_age_ms), ("timeout_ms", timeout_ms)):
            if type(value) is not int or value <= 0:
                raise ValueError(f"{key} 必须为正整数")
        if type(replay) is not bool:
            raise ValueError("replay 必须为布尔值")

        self.publish, self.report = publish, report
        self.yaw_deg, self.replay = yaw_deg, replay
        self.max_age_ns = max_age_ms * 1_000_000
        self.timeout_ns = timeout_ms * 1_000_000
        self.wall_ns, self.steady_ns = wall_ns, steady_ns
        self.last_stamp_ns = None
        self.counts = Counter()
        self.rejects = Counter()
        self._window_start = steady_ns()
        self._snapshot = self.counts.copy()
        self._last_seen = dict(raw=self._window_start, valid=self._window_start)
        # Include initial wait and silence in progress, even before recovery.
        self.max_gap_ns = dict(raw=0, valid=0)
        self._timed_out = set()
        self._all_missing = False
        self._last_error = None

    def _timeouts(self, now):
        for kind, last in self._last_seen.items():
            gap = now - last
            self.max_gap_ns[kind] = max(self.max_gap_ns[kind], gap)
            if gap >= self.timeout_ns and kind not in self._timed_out:
                self._timed_out.add(kind)
                self.report("warning", f"{kind}_timeout 已等待 {gap/1e6:.0f} ms")

    def _seen(self, kind, now):
        self._last_seen[kind] = now
        if kind in self._timed_out:
            self._timed_out.remove(kind)
            self.report("info", f"{kind}_recovered 数据恢复")

    def _reject(self, reason, detail):
        self.rejects[reason] += 1
        if reason != self._last_error:
            self.report("warning", f"drop={reason} {detail}")
        self._last_error = reason
        return False

    def receive(self, scan):
        """Submit exactly one message on success. Rejections do not advance scan_id."""
        now = self.steady_ns()
        wall = None if self.replay else self.wall_ns()
        self._timeouts(now)  # catch a gap even when the next scan beats the timer
        self._seen("raw", now)
        self.counts["raw"] += 1
        try:
            msg = analyze(scan, self.counts["published"] + 1, yaw_deg=self.yaw_deg).message
            stamp = msg["t_ns"]
            if self.last_stamp_ns is not None and stamp <= self.last_stamp_ns:
                reason = "duplicate" if stamp == self.last_stamp_ns else "backwards"
                return self._reject(reason, f"t_ns={stamp} last={self.last_stamp_ns}")
            if wall is not None and abs(wall - stamp) > self.max_age_ns:
                reason = "stale" if stamp < wall else "future"
                return self._reject(reason, f"age_ms={(wall-stamp)/1e6:.1f}")
            text = json.dumps(msg, allow_nan=False, separators=(",", ":"))
        except (ValueError, OverflowError) as exc:
            return self._reject("invalid", str(exc))

        try:
            self.publish(text)
        except RuntimeError as exc:
            return self._reject("publish_failed", str(exc))
        self.last_stamp_ns = stamp
        self.counts["published"] += 1
        self._last_error = None
        missing = not any(msg["valid"])
        if missing:
            self.counts["all_missing"] += 1
        else:
            published_at = self.steady_ns()
            self._timeouts(published_at)
            self.counts["valid"] += 1
            self._seen("valid", published_at)
        if missing != self._all_missing:
            self._all_missing = missing
            if missing:
                self.report("warning", "all_missing 八区均缺测")
            else:
                self.report("info", "measurements_recovered 已恢复有效距离")
        return True

    def poll(self):
        """Check both timeouts and report interval rates about once per second."""
        now = self.steady_ns()
        self._timeouts(now)
        elapsed = now - self._window_start
        if elapsed < 1_000_000_000:
            return
        parts = []
        for key in ("raw", "published", "valid"):
            delta = self.counts[key] - self._snapshot[key]
            parts.append(f"{key}_hz={delta * 1e9 / elapsed:.2f}")
        for key, gap in self.max_gap_ns.items():
            parts.append(f"max_{key}_gap_ms={gap / 1e6:.1f}")
        self._window_start, self._snapshot = now, self.counts.copy()
        self.report("info", " ".join(parts) +
                    f" published={self.counts['published']} all_missing={self.counts['all_missing']}"
                    f" drops={dict(self.rejects)} timeout={sorted(self._timed_out)}")
