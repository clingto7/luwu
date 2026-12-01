"""Causal heading smoother for offline evaluation, not a validated estimator.

Input is degrees with timestamps in seconds. Output is continuous/unwrapped.
No commanded direction is used: real reversals must remain observable.
"""
import math
import statistics
from collections import deque


def angle_delta(value, reference):
    return (value - reference + 180) % 360 - 180


class HeadingFilter:
    def __init__(self, window=1, tau_s=0.08, max_gap_s=0.25):
        if window not in (1, 3) or not math.isfinite(tau_s) or tau_s < 0:
            raise ValueError('Expected window 1 or 3, finite nonnegative tau')
        if not math.isfinite(max_gap_s) or max_gap_s <= 0:
            raise ValueError('Expected positive finite maximum gap')
        self.values = deque(maxlen=window)
        self.tau = tau_s
        self.max_gap = max_gap_s
        self.last_time = None
        self.last_raw = None
        self.unwrapped = None
        self.output = None
        self.reset_count = 0

    def update(self, timestamp, heading):
        if not math.isfinite(timestamp) or not math.isfinite(heading):
            raise ValueError('Nonfinite sensor input')
        if self.last_time is not None and timestamp <= self.last_time:
            raise ValueError('Non-increasing sensor timestamp')
        dt = None if self.last_time is None else timestamp - self.last_time
        reset = dt is None or dt > self.max_gap
        value = heading if self.unwrapped is None else self.unwrapped + angle_delta(heading, self.last_raw)
        if reset:
            self.values.clear()
            self.output = value
            self.reset_count += 1
        self.values.append(value)
        target = statistics.median(self.values)
        if not reset:
            alpha = 1 if self.tau == 0 else -math.expm1(-dt / self.tau)
            self.output += alpha * (target - self.output)
        self.last_time, self.last_raw, self.unwrapped = timestamp, heading, value
        return self.output

    def is_fresh(self, now):
        return (self.last_time is not None and math.isfinite(now)
                and 0 <= now - self.last_time <= self.max_gap)
