"""Row sources: bbstream_cli's CSV (live, from a pipe or a growing file), or a .BFL log (replay on a PC).

Both yield (t_wall, block), where block is (N, len(names)) float with NaN for columns the log lacks,
in the order of the `names` passed in. Only these columns are parsed.
"""

import os
import sys
import time

import numpy as np


class CsvSource:
    """bbstream_cli -o CSV: a header line (column names, ', ' separated), then integer rows.

    A new header line (a log with other fields) is handled. With follow=True a regular file is
    read like `tail -f` (stop with Ctrl-C, or after idle_timeout_s without new rows).
    """

    def __init__(self, path, names, batch=64, follow=False, idle_timeout_s=None):
        self.path = path
        self.names = list(names)
        self.batch = batch
        self.follow = follow
        self.idle_timeout_s = idle_timeout_s
        self.idx = None

    def _set_header(self, line):
        cols = [c.strip() for c in line.split(",")]
        pos = {c: i for i, c in enumerate(cols)}
        self.idx = [pos.get(n, -1) for n in self.names]
        self.n_cols = len(cols)

    def _parse(self, line):
        parts = line.split(",")
        if len(parts) != self.n_cols:
            return None  # partial line
        return [float(parts[i]) if i >= 0 else np.nan for i in self.idx]

    def __iter__(self):
        f = sys.stdin if self.path == "-" else open(self.path, "r")
        rows = []
        last_data = time.time()
        pending = ""
        try:
            while True:
                line = f.readline()
                if not line:
                    if rows:
                        yield np.array(rows)
                        rows = []
                    if not self.follow:
                        return
                    if self.idle_timeout_s is not None and time.time() - last_data > self.idle_timeout_s:
                        return
                    time.sleep(0.05)
                    continue
                if not line.endswith("\n"):  # growing file: rest of the line comes later
                    pending += line
                    continue
                line, pending = pending + line, ""
                last_data = time.time()
                c0 = line.lstrip()[:1]
                if c0 and not (c0.isdigit() or c0 == "-"):
                    if rows:
                        yield np.array(rows)
                        rows = []
                    self._set_header(line)
                    continue
                if self.idx is None:
                    continue
                r = self._parse(line)
                if r is not None:
                    rows.append(r)
                if len(rows) >= self.batch:
                    yield np.array(rows)
                    rows = []
        finally:
            if f is not sys.stdin:
                f.close()


class BflSource:
    """Replay a .BFL with indiflight_log_tools (raw blackbox_decode values = bbstream values)."""

    def __init__(self, path, names, batch=64, log_id=1, crop=None):
        from indiflight_log_tools import IndiflightLog
        self.log = IndiflightLog(path, logId=log_id)
        self.params = self.log.parameters
        raw = self.log.raw
        cols = {c.strip(): c for c in raw.columns}
        n = len(raw)
        self.data = np.column_stack([raw[cols[nm]].to_numpy(dtype=float) if nm in cols else np.full(n, np.nan)
                                     for nm in names])
        if "loopIteration" in names and "loopIteration" not in cols and raw.index.name == "loopIteration":
            self.data[:, names.index("loopIteration")] = raw.index.to_numpy(dtype=float)
        if crop is not None:  # (start, end) in s from the first sample, as IndiflightLog(resetTime=True)
            t = self.data[:, names.index("time")] * 1e-6
            t = t - t[0]
            self.data = self.data[(t >= crop[0]) & (t <= crop[1])]
        self.batch = batch

    def __iter__(self):
        for k in range(0, len(self.data), self.batch):
            yield self.data[k:k + self.batch]
