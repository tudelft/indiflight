"""Streaming pipeline: raw rows -> SI -> filter -> phases -> statistics -> fits.

Memory is bounded: rows are processed in blocks and forgotten. The Estimator keeps the statistics
(model.Statistics) and a buffer of the filtered samples (about 50 kB per second of flight), from
which it rebuilds the statistics for another wind direction, and computes the refinement grids.
"""

import time
from dataclasses import replace

import numpy as np

from . import units as Units
from .filters import FilterBank
from .model import Statistics, wind_dir_from_deg
from .phases import PHASES, PhaseTracker

# filtered channels
_CH = dict(O=slice(0, 3), acc=slice(3, 6), w=slice(6, 8), d=slice(8, 10), q=slice(10, 14), v=slice(14, 17))
_NCH = 17
_GROUPS = ("gyro", "acc", "omega", "servo", "quat", "vel")
WIND_VALID = 2 | 4  # wind_state bits: the fit of either spin direction is valid


def _unit(v):
    v = np.asarray(v, dtype=float)
    n = np.linalg.norm(v)
    if n == 0:
        raise ValueError("wind direction must not be zero")
    return v / n


def _angle_deg(a, b):
    return float(np.degrees(np.arccos(np.clip(a @ b, -1., 1.))))


class Estimator:
    """Statistics, sample buffer and the wind.

    Wind direction: `wind_dir` (N, E, D, where the air moves to) if given, else the latest valid
    onboard estimate in the stream (wind_dir, wind_state). It is the start of a local search
    (fit_dir, at most max_dir_change_deg away). Without any direction the airspeed is the ground
    speed. Wind speed: estimated on the grid of cfg.wind_speeds, or fixed by wind_speed, which
    then also turns off the direction search (wind = wind_speed * direction, nothing estimated).
    """
    KEYS = ("O", "Odot", "acc", "w", "wdot", "d", "dd", "ddd", "q", "v")

    def __init__(self, cfg, wind_dir="log", wind_speed=None, fit_dir=True, max_dir_change_deg=20.,
                 refine=2, buffer_s=1800., log=print):
        self.cfg = cfg
        self.wind_dir = wind_dir
        self.wind_speed = wind_speed
        self.fit_dir = fit_dir and wind_speed is None
        self.max_dir_change = np.radians(max_dir_change_deg)
        self.refine = refine
        self.buffer_s = buffer_s
        self.log = log
        self.fs = None
        self.reset()

    def reset(self):
        self.given_dir = None if isinstance(self.wind_dir, str) else _unit(self.wind_dir)
        self.log_dir = None          # latest valid onboard estimate (unit vector, air moves to)
        self.log_dir_deg = None
        self.buffer = []
        self.buffered = 0
        self.buffer_full = False
        self._dir_cache = None
        self.stats = None
        if self.given_dir is not None:  # known from the start: accumulate as the samples come
            self.stats = Statistics(self._grid_cfg(self.given_dir), wind_dir=self.given_dir)

    @property
    def count(self):
        return self.stats.count if self.stats is not None else np.zeros(len(PHASES), dtype=int)

    def _grid_cfg(self, wdir, cfg=None):
        cfg = cfg or self.cfg
        if wdir is None:
            return replace(cfg, wind_speeds=np.array([0.]))
        if self.wind_speed is not None:
            return replace(cfg, wind_speeds=np.array([float(self.wind_speed)]))
        return cfg

    # --- input -----------------------------------------------------------------------------------

    def observe(self, wind_dir, wind_state):
        """Track the onboard wind direction estimate (wind_dir: from, 0.1 deg; wind_state bits)."""
        ok = np.isfinite(wind_state) & np.isfinite(wind_dir) & \
            ((np.nan_to_num(wind_state).astype(int) & WIND_VALID) != 0)
        if ok.any():
            k = np.flatnonzero(ok)[-1]
            self.log_dir_deg = float(wind_dir[k]) / 10.
            self.log_dir = wind_dir_from_deg(self.log_dir_deg)

    def start_dir(self):
        if self.given_dir is not None:
            return self.given_dir, "--wind-dir"
        if self.log_dir is not None:
            return self.log_dir, f"onboard estimate, from {self.log_dir_deg:.1f} deg"
        return None, None

    def add(self, labels, s):
        keep = labels >= 0
        if not keep.any():
            return
        if not self.buffer_full:
            self.buffer.append((labels[keep].astype(np.int8), {k: s[k][keep].astype(np.float32) for k in self.KEYS}))
            self.buffered += int(keep.sum())
            if self.fs and self.buffered > self.buffer_s * self.fs:
                self.buffer_full = True
                self.log(f"WARNING: sample buffer full ({self.buffer_s:g} s): no more rebuilds for another wind "
                         "direction, no refinement")
        if self.stats is not None:
            self.stats.add(labels, s)

    # --- buffer ----------------------------------------------------------------------------------

    def _buffer_chunks(self, ch=1024):
        """The buffer in chunks of ch samples (bounds the temporary grid arrays, G x ch x 15 doubles)."""
        if not self.buffer:
            return
        if len(self.buffer) > 1:  # merge once, so that chunks are long
            labs = np.concatenate([lab for lab, _ in self.buffer])
            sig = {k: np.concatenate([s[k] for _, s in self.buffer]) for k in self.KEYS}
            self.buffer = [(labs, sig)]
        labs, sig = self.buffer[0]
        for a in range(0, len(labs), ch):
            yield labs[a:a + ch].astype(int), {k: v[a:a + ch].astype(float) for k, v in sig.items()}

    def _from_buffer(self, cfg, wdir):
        st = Statistics(cfg, wind_dir=wdir)
        for lab, sig in self._buffer_chunks():
            st.add(lab, sig)
        return st

    def _use_dir(self, wdir):
        """Statistics for the direction wdir: rebuilt from the buffer if they were made for another one."""
        have = None if self.stats is None else self.stats.wind_dir
        same = (wdir is None and have is None and self.stats is not None) or (
            wdir is not None and have is not None and _angle_deg(wdir, have) <= 0.5)
        if same:
            return
        if self.buffer_full and self.stats is not None:
            self.log("WARNING: the wind direction changed, but the buffer is incomplete: keeping the old statistics")
            return
        t0 = time.perf_counter()
        self.stats = self._from_buffer(self._grid_cfg(wdir), wdir)
        self.log(f"statistics built for the wind direction {None if wdir is None else np.round(wdir, 3)} "
                 f"from {self.buffered} buffered samples in {time.perf_counter() - t0:.1f} s")

    # --- wind direction search -------------------------------------------------------------------

    def _dir_cost(self, psi, weights):
        """Least weighted residual over a coarse speed grid (phi fixed) for the direction psi (air moves to)."""
        cfg = self.cfg
        sp = np.asarray(cfg.wind_speeds, float)
        speeds = np.arange(sp.min(), sp.max() + 1e-9, 1.) if len(sp) > 1 else sp
        n = np.array([np.cos(psi), np.sin(psi), 0.])
        st = self._from_buffer(replace(cfg, wind_speeds=speeds, phi_grid=np.array([np.median(cfg.phi_grid)])), n)
        C, w, _ = st.scan(weights=weights)
        if C is None:
            return np.inf, w, 0.
        c = C[:, 0]
        (v, cmin), _ = _parabola(speeds, c, int(np.argmin(c)))
        return cmin, w, v

    def _fit_direction(self, wdir0):
        """Local search around wdir0: parabola steps of 4 and 1.5 deg, at most max_dir_change away."""
        t0 = time.perf_counter()
        psi0 = float(np.arctan2(wdir0[1], wdir0[0]))
        c0, w, v = self._dir_cost(psi0, None)
        psi, n = psi0, 1
        for h in np.radians([4., 1.5]):
            for _ in range(4):  # move on while the parabola's vertex lies beyond the bracket
                cm, _, _ = self._dir_cost(psi - h, w)
                cp, _, _ = self._dir_cost(psi + h, w)
                den = cm - 2. * c0 + cp
                off = 0.5 * h * (cm - cp) / den if den > 0 else (h if cp < cm else -h)
                off = float(np.clip(off, -h, h))
                new = psi0 + float(np.clip(psi + off - psi0, -self.max_dir_change, self.max_dir_change))
                at_limit = new != psi + off
                psi = new
                c0, _, v = self._dir_cost(psi, w)
                n += 3
                if abs(off) < h or at_limit:
                    break
        if v < 0.5:
            self.log(f"wind direction search: speed {v:.2f} m/s too low to tell a direction, kept the start")
            return wdir0, None
        from_deg = (np.degrees(psi) + 180.) % 360.
        self.log(f"wind direction search: from {from_deg:.1f} deg ({np.degrees(psi - psi0):+.1f} from the start), "
                 f"about {v:.1f} m/s, {n} evaluations in {time.perf_counter() - t0:.1f} s")
        if abs(abs(psi - psi0) - self.max_dir_change) < 1e-9:
            self.log("WARNING: the wind direction search stopped at --max-dir-change")
        return np.array([np.cos(psi), np.sin(psi), 0.]), from_deg

    # --- solve -----------------------------------------------------------------------------------

    def solve(self, final=True):
        """Fit. final=False (updates during the flight): reuse the searched direction while its start is the same."""
        wdir, src = self.start_dir()
        if wdir is None:
            src = "no wind direction (none given, no valid onboard estimate): airspeed = ground speed"
        elif self.wind_speed is not None:
            src += ", speed fixed by --wind-speed"
        elif self.fit_dir and self.buffered and not self.buffer_full:
            key = tuple(np.round(wdir, 4))
            if final or self._dir_cache is None or self._dir_cache[0] != key:
                self._dir_cache = (key,) + self._fit_direction(wdir)
            fitted, from_deg = self._dir_cache[1:]
            if from_deg is not None:
                src = f"searched, from {from_deg:.1f} deg (start: {src})"
                wdir = fitted
        if self.stats is None and not self.buffered:
            return None
        self._use_dir(wdir)
        res = self.stats.solve(wind_source=src)
        if res is not None and self.refine > 0 and not self.buffer_full:
            res = self._refine(res, src)
        if res is not None and wdir is None:
            res.wind_speed = res.wind_speed_std = float("nan")
        return res

    def _refine(self, res, src):
        """Exact local grids around the estimate, from the buffer (the coarse grid is interpolated)."""
        cfg = self.stats.cfg
        hv = _step(cfg.wind_speeds)
        hp = _step(cfg.phi_grid)
        coarse = res
        for _ in range(self.refine):
            hv, hp = hv / 4., hp / 4.
            sp = np.unique(np.clip(res.wind_speed + hv * np.array([-1., 0., 1.]), 0., None)) if hv else cfg.wind_speeds
            ph = np.unique(np.clip(res.phi + hp * np.array([-1., 0., 1.]), 0., None)) if hp else cfg.phi_grid
            st = self._from_buffer(replace(cfg, wind_speeds=sp, phi_grid=ph), self.stats.wind_dir)
            res = st.solve(wind_source=src, weights=coarse.weights)
        res.cost_grid, res.grid_Vw, res.grid_phi = coarse.cost_grid, coarse.grid_Vw, coarse.grid_phi
        return res


def _parabola(x, c, i):
    """Parabola through the minimum node and its neighbours: ((vertex, value), curvature)."""
    if len(x) < 3:
        return (float(x[i]), float(c[i])), None
    j = min(max(i, 1), len(x) - 2)
    a2, a1, a0 = np.polyfit(x[j - 1:j + 2], c[j - 1:j + 2], 2)
    if a2 <= 0:
        return (float(x[i]), float(c[i])), None
    v = float(np.clip(-a1 / (2 * a2), x[0], x[-1]))
    return (v, float(a2 * v * v + a1 * v + a0)), 2. * a2


def _step(grid):
    g = np.asarray(grid, dtype=float)
    return float(np.min(np.diff(g))) if len(g) > 1 else 0.


class Pipeline:
    def __init__(self, est, units, filter_hz=10., fs=None, warmup_s=0.5, gap_s=0.05, update_every_s=None,
                 tracker=None, on_result=None, uplink=None, log=print):
        self.est = est
        self.uplink = uplink  # uplink.Uplink: gets the FC's acks from the stream
        self.units = units
        self.filter_hz = filter_hz
        self.fs = fs
        self.warmup_s = warmup_s
        self.gap_s = gap_s
        self.update_every_s = update_every_s
        self.tracker = tracker or PhaseTracker()
        self.on_result = on_result or (lambda kind, t, res, ms: None)
        self.log = log

        groups = Units.needed_columns()
        self.names = []
        self.slices = {}
        for g, (cols, _) in groups.items():
            self.slices[g] = slice(len(self.names), len(self.names) + len(cols))
            self.names += cols
        self.required = {g for g, (_, req) in groups.items() if req}
        self._new_log()

    def _new_log(self):
        self.est.reset()
        self.tracker.reset()
        self.bank = None
        self.t_prev = None
        self.t_warm = None
        self.final_done = False
        self.last_update_t = None
        self.t_last = None
        self.checked = False
        self.rows = 0

    def _check_columns(self, block):
        missing = [g for g in sorted(self.required) if np.all(np.isnan(block[:, self.slices[g]]))]
        if missing:
            raise ValueError(f"the stream has no columns for {missing}")
        has_phase = not np.all(np.isnan(block[:, self.slices['fc_phase']]))
        self.tracker.has_fc_phase = has_phase
        if not has_phase:
            self.log("WARNING: no fc_phase column (firmware without it): every armed sample with motors running "
                     "is 'launch', and no fit is triggered before the end of the stream")
        self.checked = True

    def _col(self, block, g):
        return Units.to_si(g, block[:, self.slices[g]], self.units)

    def feed(self, block):
        if len(block) == 0:
            return
        if not self.checked:
            self._check_columns(block)
        if self.uplink is not None:
            self.uplink.observe(block[:, self.slices['ext_model_id']][:, 0],
                                block[:, self.slices['ext_model_status']][:, 0])
        t = self._col(block, "time")[:, 0]
        # a new log (bbstream: time restarts after re-arming) -> new statistics
        if self.t_prev is not None and t[0] < self.t_prev - 1.:
            self.end(reason="new log")
            self._new_log()
            self._check_columns(block)
        if self.fs is None:
            dt = np.diff(t)
            dt = dt[dt > 0]
            if len(dt) < 5:
                return  # too short to tell the rate; bbstream blocks are much longer
            self.fs = 1. / np.median(dt)
            self.est.fs = self.fs
            self.log(f"sample rate {self.fs:.1f} Hz (from the time column)")
        if self.bank is None:
            self.bank = FilterBank([self.filter_hz] * _NCH, self.fs)

        x = np.nan_to_num(np.hstack([self._col(block, g) for g in _GROUPS]))
        # gaps (lost rows): restart the filter, skip the warm-up after it
        n = len(t)
        start = 0
        breaks = [k for k in range(n) if (k == 0 and (self.t_prev is None or t[0] - self.t_prev > self.gap_s))
                  or (k > 0 and t[k] - t[k - 1] > self.gap_s)]
        y, yd, ydd = np.empty_like(x), np.empty_like(x), np.empty_like(x)
        for b in breaks + [n]:
            if b > start:
                y[start:b], yd[start:b], ydd[start:b] = self.bank.run(t[start:b], x[start:b], second=True)
            if b < n:
                self.bank.reset()
                self.t_warm = t[b] + self.warmup_s
            start = b
        valid = t >= self.t_warm
        self.t_prev = t[-1]

        s = dict(O=y[:, _CH['O']], Odot=yd[:, _CH['O']], acc=y[:, _CH['acc']], w=y[:, _CH['w']],
                 wdot=yd[:, _CH['w']], d=y[:, _CH['d']], dd=yd[:, _CH['d']], ddd=ydd[:, _CH['d']],
                 q=y[:, _CH['q']], v=y[:, _CH['v']])
        self.est.observe(block[:, self.slices['wind_dir']][:, 0], block[:, self.slices['wind_state']][:, 0])
        fc_phase = np.nan_to_num(block[:, self.slices['fc_phase']][:, 0])
        tt = np.nan_to_num(block[:, self.slices['tt_active']][:, 0])
        motor = self._col(block, "motor").max(axis=1)
        speed = np.linalg.norm(s['v'], axis=1)
        rate = np.linalg.norm(s['O'], axis=1)
        labels, trigger = self.tracker.label(t, fc_phase, tt, motor, speed, rate)
        labels[~valid] = -1

        if trigger is not None and not self.final_done:
            k = trigger + 1
            self.est.add(labels[:k], {a: v[:k] for a, v in s.items()})
            self._emit("final", t[trigger])
            self.final_done = True
            self.est.add(labels[k:], {a: v[k:] for a, v in s.items()})
        else:
            self.est.add(labels, s)
        self.rows += n
        self.t_last = t[-1]

        if self.update_every_s and not self.final_done and labels[-1] == PHASES.index("waypoints"):
            if self.last_update_t is None:
                self.last_update_t = t[-1]
            elif t[-1] - self.last_update_t >= self.update_every_s:
                self._emit("update", t[-1])
                self.last_update_t = t[-1]

    def solve(self, final=True):
        t0 = time.perf_counter()
        res = self.est.solve(final=final)
        return res, (time.perf_counter() - t0) * 1e3

    def _emit(self, kind, t):
        res, ms = self.solve(final=kind != "update")
        if res is None:
            self.log(f"[{kind}] t = {t:.2f} s: too few samples to fit")
            return
        self.on_result(kind, t, res, ms)

    def end(self, reason="end of stream"):
        if not self.final_done and self.est.buffered > 0:
            self.log(f"{reason}: no fit was triggered, fitting on everything so far")
            self._emit("end", self.t_last)
            self.final_done = True
