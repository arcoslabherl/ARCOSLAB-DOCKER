"""Timing statistics for the stream's log line."""

import threading


class TimingStats:
    """Count, mean and max of a duration, between two ``take()`` calls."""

    def __init__(self):
        self.lock = threading.Lock()
        self.count = 0
        self.total = 0.0
        self.max = 0.0

    def add(self, value):
        with self.lock:
            self.count += 1
            self.total += value
            self.max = max(self.max, value)

    def take(self):
        """(count, mean, max) since the last take; mean and max 0 if none."""
        with self.lock:
            count, total, biggest = self.count, self.total, self.max
            self.count, self.total, self.max = 0, 0.0, 0.0
        return count, (total / count if count else 0.0), biggest
