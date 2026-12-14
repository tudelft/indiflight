"""Row sources: bbstream_cli's CSV (live, from a pipe or a growing file), or a .BFL log (replay on a PC).

Both yield (t_wall, block), where block is (N, len(names)) float with NaN for columns the log lacks,
in the order of the `names` passed in. Only these columns are parsed.
"""

import os
import queue
import sys
import threading
import time

import numpy as np


class CsvSource:
    """bbstream_cli -o CSV: a header line (column names, ', ' separated), then integer rows.

    A new header line (a log with other fields) is handled. With follow=True a regular file is
    read like `tail -f` (stop with Ctrl-C, or after idle_timeout_s without new rows).
    With pause_s, an empty block is yielded once when no rows came for that long (the log has ended,
    e.g. at disarm: bbstream_cli just stops writing). A pipe (stdin) is then read by a thread, so a
    blocking read does not hide the pause.
    """

    def __init__(self, path, names, batch=64, follow=False, idle_timeout_s=None, pause_s=None):
        self.path = path
        self.names = list(names)
        self.batch = batch
        self.follow = follow
        self.idle_timeout_s = idle_timeout_s
        self.pause_s = pause_s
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

    @staticmethod
    def _threaded(f):
        """readline() for a pipe that returns None every 50 ms without data, and '' at EOF.

        The thread only reads lines into a queue; parsing and fitting stay in the main thread. An
        exception while reading is raised in the main thread (as without the thread), not lost. The
        queue is unbounded: while a fit runs, the lines collect here instead of in the 64 kB pipe
        buffer, where bbstream_cli would block on a full pipe."""
        q = queue.Queue()

        def run():
            try:
                for line in iter(f.readline, ""):
                    q.put(line)
                q.put("")
            except BaseException as e:  # noqa: B036 - handed to the main thread
                q.put(e)
        threading.Thread(target=run, daemon=True).start()

        def readline():
            try:
                item = q.get(timeout=0.05)
            except queue.Empty:
                return None
            if isinstance(item, BaseException):
                raise item
            return item
        return readline

    def __iter__(self):
        f = sys.stdin if self.path == "-" else open(self.path, "r")
        threaded = self.pause_s is not None and f is sys.stdin
        readline = self._threaded(f) if threaded else f.readline
        rows = []
        last_data = time.time()
        paused = True  # nothing to report before the first rows
        pending = ""
        try:
            while True:
                line = readline()
                if not line:
                    if rows:
                        yield np.array(rows)
                        rows = []
                    if line == "" and (threaded or not self.follow):
                        return  # EOF
                    if self.idle_timeout_s is not None and time.time() - last_data > self.idle_timeout_s:
                        return
                    if self.pause_s is not None and not paused and time.time() - last_data > self.pause_s:
                        paused = True
                        yield np.empty((0, len(self.names)))
                    if not threaded:
                        time.sleep(0.05)
                    continue
                if not line.endswith("\n"):  # growing file: rest of the line comes later
                    pending += line
                    continue
                line, pending = pending + line, ""
                last_data = time.time()
                paused = False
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
    """Replay a .BFL with indiflight_log_tools (raw blackbox_decode values = bbstream values). log_id None: all
    logs of the file one after the other, as bbstream streams them (a log whose time restarts starts a new fit
    in the Pipeline; a log that continues the time, e.g. after a logging restart in flight, goes into the same
    fit). The header values are those of the first log."""

    def __init__(self, path, names, batch=64, log_id=None, crop=None):
        from indiflight_log_tools import IndiflightLog
        ids = [log_id] if log_id is not None else list(range(1, count_logs(path) + 1)) or [1]
        parts = []
        self.params = None
        for i in ids:
            log = IndiflightLog(path, logId=i)
            if self.params is None:
                self.params = log.parameters
            raw = log.raw
            cols = {c.strip(): c for c in raw.columns}
            n = len(raw)
            d = np.column_stack([raw[cols[nm]].to_numpy(dtype=float) if nm in cols else np.full(n, np.nan)
                                 for nm in names])
            if "loopIteration" in names and "loopIteration" not in cols and raw.index.name == "loopIteration":
                d[:, names.index("loopIteration")] = raw.index.to_numpy(dtype=float)
            parts.append(d)
        self.n_logs = len(ids)
        self.data = np.vstack(parts)
        if crop is not None:  # (start, end) in s from the first sample, as IndiflightLog(resetTime=True)
            t = self.data[:, names.index("time")] * 1e-6
            t = t - t[0]
            self.data = self.data[(t >= crop[0]) & (t <= crop[1])]
        self.batch = batch

    def __iter__(self):
        for k in range(0, len(self.data), self.batch):
            yield self.data[k:k + self.batch]


def count_logs(path):
    """Number of logs in a .BFL (each starts with the blackbox header's first line)."""
    with open(path, "rb") as f:
        return f.read().count(b"H Product:Blackbox flight data recorder")
