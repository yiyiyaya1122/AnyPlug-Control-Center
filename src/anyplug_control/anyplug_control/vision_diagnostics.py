"""Read-only live DPI diagnostics. Count exposures, not duplicate ROS messages."""
from collections import deque
from math import isfinite


class VisionDiagnostics:
    def __init__(self):
        self.frames = deque(maxlen=512)
        self.last_error = None
        self.last_gap = self.last_lateral = float("nan")
        self.last_log = -1e9
        self.last_op = ""

    def record(self, stamp_ns, now, error=None, fallback=False):
        self.frames.append((stamp_ns, now, error is None, bool(fallback)))
        if error is not None:
            self.last_error = (now, " ".join(str(error).split())[:180])

    def counts(self, now, window):
        unique = {}
        for item in self.frames:
            stamp, received, valid = item[0], item[1], item[2]
            if now - window <= received <= now:
                unique[stamp] = valid or unique.get(stamp, False)
        return sum(unique.values()), len(unique)

    def fallback_count(self, now, window):
        unique = set()
        for item in self.frames:
            stamp, received, valid = item[0], item[1], item[2]
            fb = item[3] if len(item) > 3 else False
            if valid and fb and now - window <= received <= now:
                unique.add(stamp)
        return len(unique)

    def describe(self, node):
        # A telemetry failure must never interrupt the controller's stop path.
        try:
            return self._describe(node)
        except Exception as exc:
            return f"Diagnostics unavailable ({type(exc).__name__})"

    def _describe(self, node):
        now = node.adapter.now_s()
        target = node.latest_target
        age = f"{(now - target.stamp_s)*1000:.0f} ms" if target else "n/a"
        history = node.history
        valid, total = self.counts(now, history.window_s)
        fb_count = self.fallback_count(now, history.window_s)
        fb_note = f", fallback {fb_count}" if fb_count else ""
        samples = history.samples
        span = (samples[-1][0] - samples[0][0]) * 1000 if samples else 0.
        vel = node._velocity_base()
        speed = "unavailable" if vel is None else f"{vel[1]*1000:+.2f} mm/s"
        if target and now - target.stamp_s > 0.40:
            speed = "stale"
        error = "none"
        if self.last_error:
            stamp, text = self.last_error
            error = f"{text} ({now-stamp:.2f} s ago)"
        gap = f"{self.last_gap:.2f} mm" if isfinite(self.last_gap) else "n/a"
        lateral = f"{self.last_lateral:.2f} mm" if isfinite(self.last_lateral) else "n/a"
        return (f"{node.operation} / {node.status.state}\n"
                f"Observation age {age}  |  Valid frames {valid}/{total} (last {history.window_s*1000:.0f} ms{fb_note})\n"
                f"Socket Vy {speed}  |  Estimator {len(samples)} samples over {span:.0f} ms\n"
                f"Last tip gap {gap}  |  Lateral error {lateral}\n"
                f"Last vision error: {error}")
