"""Per-robot upload quality. Receive time is captured before decoding."""
import math
from collections import deque


class UploadStats:
    def __init__(self):
        self.samples = deque(maxlen=100)
        self.latest = None
        self.warning = None
        self.first = self.high = None
        self.missing = set()
        self.lost = 0
        self.last_stamp = None
        self.stream = None

    def record(self, stamp, received, seq=None, stream=None):
        """Return False for late/duplicate packets so pose never rolls back."""
        valid = isinstance(stamp, (float, int)) and 0 < stamp < 1e11 and math.isfinite(stamp)
        if stream != self.stream:
            self.__init__()
            self.stream = stream
        numbered = type(seq) is int and 0 <= seq < 2**63
        if numbered:
            if self.high is not None and seq <= self.high:
                if seq < self.high and valid and self.last_stamp and stamp > self.last_stamp:
                    # Sender restarted with a newer wall timestamp.
                    self.__init__()
                    self.stream = stream
                else:
                    if seq in self.missing:
                        self.missing.remove(seq)
                        self.lost -= 1
                    return False
            if self.high is None:
                self.first = seq
            else:
                self.lost += seq - self.high - 1
                if self.missing:
                    self.missing = {n for n in self.missing if n >= seq - 256}
                self.missing.update(range(max(self.high + 1, seq - 256), seq))
            self.high = seq
        self.last_stamp = stamp if valid else None
        delay = (received - stamp) * 1000 if valid else None
        self.latest = None
        self.warning = None
        if delay is None:
            self.warning = "缺少车端时间戳"
        elif delay < 0 or delay > 60000:
            self.warning = "时间差异常，请检查两端校时"
            self.samples.clear()
        else:
            self.latest = round(delay, 2)
            self.samples.append(delay)
        return True

    def snapshot(self):
        total = self.high - self.first + 1 if self.high is not None else 0
        return {
            "latencyMs": self.latest,
            "meanMs": round(sum(self.samples) / len(self.samples), 2) if self.samples else None,
            "lossPct": round(100 * self.lost / total, 3) if total else None,
            "expected": total, "lost": self.lost, "warning": self.warning,
        }
