"""Throttle repeated *console-only* route summaries while retaining CSV events.

The runner emits all goal, safety, localization, and error messages normally.
When repeated A* replans occur for the same goal/reason, this helper prints
only periodic status; StudentRunLogger continues to record every event.
"""
from __future__ import annotations

import math


class ConsoleRateLimiter:
    def __init__(self):
        self._last_emitted = {}

    def should_print(self, key, time_s: float, interval_s: float = 20.0) -> bool:
        now = float(time_s)
        interval = max(0.0, float(interval_s))
        if not math.isfinite(now):
            raise ValueError('Console time must be finite')
        previous = self._last_emitted.get(key)
        if previous is not None and previous <= now < previous + interval:
            return False
        self._last_emitted[key] = now
        return True
