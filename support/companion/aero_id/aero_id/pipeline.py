"""Streaming pipeline: raw rows -> SI -> filter -> phases -> Estimator -> fits.

Rows are processed in blocks and forgotten. The Estimator keeps either live statistics
(model.Statistics, mode 'onboard') or a buffer of the filtered samples (about 50 kB per second of
flight, modes 'global', 'spin', 'fixed'), from which every fit is computed.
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


MODES = ("onboard", "global", "spin", "fixed")


class Estimator:
    """The wind and the fit, in one of four modes (`mode`):

    onboard  The wind direction from `wind_dir` (N, E, D, where the air moves to), else the onboard
             estimate in the stream, taken when the waypoints start (the direction the firmware turned
             the plan to; the latest valid one if a fit comes earlier). It is never changed. The
             statistics are accumulated live along it (samples before it is known are buffered and added
             once), so fits are cheap. Wind speed and phi: grid, parabola, statistics interpolated there;
             no refinement (that would need the samples again).
    global   After the data collection: wind direction searched globally (every 30 deg, then parabola
             steps) and wind speed (grid, refined) on all fit phases, from the sample buffer.
    spin     As global, but the wind (direction and speed) from the spin phase alone (all fit phases if
             there was no spin).
    fixed    The wind is `wind` (N, E): neither direction nor speed is estimated.

    In global, spin and fixed, the fit itself is then made with that wind on all fit phases, phi on an
    exact grid with `refine` levels, all from the buffer. No statistics are accumulated during the flight.
    """
    KEYS = ("O", "Odot", "acc", "w", "wdot", "d", "dd", "ddd", "q", "v")

    def __init__(self, cfg, mode="global", wind_dir=None, wind=None, refine=2, log=print):
        if mode not in MODES:
            raise ValueError(f"mode {mode!r}, choose from {MODES}")
        if mode == "fixed" and wind is None:
            raise ValueError("mode 'fixed' needs the wind")
        self.cfg = cfg
        self.mode = mode
        self.wind_dir = None if wind_dir is None else _unit(wind_dir)
        self.wind = None if wind is None else np.array([wind[0], wind[1], 0.], dtype=float)
        self.refine = refine
        self.log = log
        self.fs = None
        self.reset()

    def reset(self):
        self.onboard_dir = None      # latest valid onboard estimate (unit vector, air moves to)
        self.onboard_deg = None
        self.buffer = []
        self.buffered = 0
        self.count = np.zeros(len(PHASES), dtype=np.int64)
        self.stats = None            # onboard mode: live statistics along the locked direction
        self.locked = None           # onboard mode: (direction or None, source)
        if self.mode == "onboard" and self.wind_dir is not None:
            self._lock(self.wind_dir, "--wind-dir")

    # --- input -----------------------------------------------------------------------------------

    def observe(self, wind_dir, wind_state):
        """Track the onboard wind direction estimate (wind_dir: from, 0.1 deg; wind_state bits)."""
        ok = np.isfinite(wind_state) & np.isfinite(wind_dir) & \
            ((np.nan_to_num(wind_state).astype(int) & WIND_VALID) != 0)
        if ok.any():
            k = np.flatnonzero(ok)[-1]
            self.onboard_deg = float(wind_dir[k]) / 10.
            self.onboard_dir = wind_dir_from_deg(self.onboard_deg)

    def add(self, labels, s):
        keep = labels >= 0
        if not keep.any():
            return
        for p in np.unique(labels[keep]):
            self.count[p] += int(np.sum(labels == p))
        if self.mode == "onboard" and self.locked is None and np.any(labels == PHASES.index("waypoints")):
            self._lock_onboard()
        if self.stats is not None:
            self.stats.add(labels, s)
            return
        self.buffer.append((labels[keep].astype(np.int8), {k: s[k][keep].astype(np.float32) for k in self.KEYS}))
        self.buffered += int(keep.sum())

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

    def _from_buffer(self, cfg, wdir, phases=None):
        """Statistics from the buffer; only the samples of `phases` (default: all)."""
        st = Statistics(cfg, wind_dir=wdir)
        keep = None if phases is None else np.array([PHASES.index(p) for p in phases])
        for lab, sig in self._buffer_chunks():
            if keep is not None:
                lab = np.where(np.isin(lab, keep), lab, -1)
            st.add(lab, sig)
        return st

    # --- onboard mode: lock the direction, then accumulate live -----------------------------------

    def _lock_onboard(self):
        if self.onboard_dir is not None:
            self._lock(self.onboard_dir, f"onboard estimate, from {self.onboard_deg:.1f} deg")
        else:
            self.log("WARNING: no valid onboard wind estimate: airspeed = ground speed")
            self._lock(None, "no onboard wind estimate: airspeed = ground speed")

    def _lock(self, wdir, src):
        cfg = self.cfg if wdir is not None else replace(self.cfg, wind_speeds=np.array([0.]))
        t0 = time.perf_counter()
        self.stats = self._from_buffer(cfg, wdir)
        self.locked = (wdir, src)
        if self.buffered:
            self.log(f"wind direction locked ({src}); statistics of {self.buffered} buffered samples "
                     f"in {time.perf_counter() - t0:.1f} s, live from now on")
        self.buffer, self.buffered = [], 0

    # --- wind search (global, spin) ----------------------------------------------------------------

    def _dir_cost(self, psi, phases, weights):
        """Least weighted residual over a coarse speed grid (1 m/s, phi fixed) for the direction psi."""
        cfg = self.cfg
        sp = np.asarray(cfg.wind_speeds, float)
        speeds = np.arange(sp.min(), sp.max() + 1e-9, 1.) if len(sp) > 1 else sp
        n = np.array([np.cos(psi), np.sin(psi), 0.])
        st = self._from_buffer(replace(cfg, wind_speeds=speeds, phi_grid=np.array([np.median(cfg.phi_grid)])), n, phases)
        C, w, _ = st.scan(phases=phases, weights=weights)
        if C is None:
            return np.inf, w, 0.
        c = C[:, 0]
        (v, cmin), _ = _parabola(speeds, c, int(np.argmin(c)))
        return cmin, w, v

    def _search_direction(self, phases, n_dirs=12):
        """Cost every 360/n_dirs deg, then parabola steps of 4 and 1.5 deg within one step of the best.
        Returns the unit vector (air moves to), or None if the best speed is below 0.5 m/s."""
        t0 = time.perf_counter()
        psis = np.arange(n_dirs) * 2. * np.pi / n_dirs
        _, w, _ = self._dir_cost(psis[0], phases, None)
        cv = [self._dir_cost(p, phases, w) for p in psis]
        k = int(np.argmin([c for c, _, _ in cv]))
        psi0 = psi = float(psis[k])
        c0, v, n = cv[k][0], cv[k][2], n_dirs + 1
        limit = 2. * np.pi / n_dirs
        for h in np.radians([4., 1.5]):
            for _ in range(4):  # move on while the parabola's vertex lies beyond the bracket
                cm, _, _ = self._dir_cost(psi - h, phases, w)
                cp, _, _ = self._dir_cost(psi + h, phases, w)
                den = cm - 2. * c0 + cp
                off = 0.5 * h * (cm - cp) / den if den > 0 else (h if cp < cm else -h)
                off = float(np.clip(off, -h, h))
                new = psi0 + float(np.clip(psi + off - psi0, -limit, limit))
                at_limit = new != psi + off
                psi = new
                c0, _, v = self._dir_cost(psi, phases, w)
                n += 3
                if abs(off) < h or at_limit:
                    break
        if v < 0.5:
            self.log(f"wind direction search: speed {v:.2f} m/s too low to tell a direction "
                     f"({n} evaluations in {time.perf_counter() - t0:.1f} s)")
            return None
        self.log(f"wind direction search on {'+'.join(sorted(phases))}: from {(np.degrees(psi) + 180.) % 360.:.1f} deg, "
                 f"about {v:.1f} m/s, {n} evaluations in {time.perf_counter() - t0:.1f} s")
        return np.array([np.cos(psi), np.sin(psi), 0.])

    def _grid_fit(self, wdir, phases, wind_speeds=None, src=None):
        """Exact fit from the buffer: grid (wind speeds x phi), parabola, then `refine` levels of exact
        3 x 3 grids around it with 4 times finer steps."""
        cfg = replace(self.cfg, phases=set(phases))
        if wind_speeds is not None:
            cfg = replace(cfg, wind_speeds=np.atleast_1d(np.asarray(wind_speeds, float)))
        res = self._from_buffer(cfg, wdir, phases).solve(wind_source=src)
        if res is None:
            return None
        coarse = res
        hv, hp = _step(cfg.wind_speeds), _step(cfg.phi_grid)
        for _ in range(self.refine):
            hv, hp = hv / 4., hp / 4.
            sp = np.unique(np.clip(res.wind_speed + hv * np.array([-1., 0., 1.]), 0., None)) if hv else cfg.wind_speeds
            ph = np.unique(np.clip(res.phi + hp * np.array([-1., 0., 1.]), 0., None)) if hp else cfg.phi_grid
            res = self._from_buffer(replace(cfg, wind_speeds=sp, phi_grid=ph), wdir, phases).solve(
                wind_source=src, weights=coarse.weights)
        res.cost_grid, res.grid_Vw, res.grid_phi = coarse.cost_grid, coarse.grid_Vw, coarse.grid_phi
        if hv == 0:  # wind speed given: no uncertainty from the fit
            res.wind_speed_std = float("nan")
        return res

    # --- solve -----------------------------------------------------------------------------------

    def _fit_phases(self):
        return [p for p in PHASES if p in self.cfg.phases and self.count[PHASES.index(p)]]

    def solve(self, final=True):
        """Fit with what has come in so far."""
        if self.mode == "onboard":
            if self.locked is None:
                if not self.buffered:
                    return None
                self._lock_onboard()
            wdir, src = self.locked
            res = self.stats.solve(wind_source=src)
            if res is not None and wdir is None:
                res.wind_speed = res.wind_speed_std = float("nan")
            return self._annotate(res)

        phases = self._fit_phases()
        if not phases:
            return None
        if self.mode == "fixed":
            V = float(np.linalg.norm(self.wind))
            wdir = self.wind / V if V > 0 else None
            src = f"fixed by --wind ({self.wind[0]:g}, {self.wind[1]:g})"
            res = self._grid_fit(wdir, phases, wind_speeds=[V] if V > 0 else [0.], src=src)
            return self._annotate(res)

        wphases = phases
        if self.mode == "spin":
            if self.count[PHASES.index("spin")]:
                wphases = ["spin"]
            else:
                self.log("WARNING: no spin phase: wind from all fit phases")
        wdir = self._search_direction(wphases)
        if wdir is None:
            src = "too little wind to tell a direction: airspeed = ground speed"
            return self._annotate(self._grid_fit(None, phases, wind_speeds=[0.], src=src))
        from_deg = (np.degrees(np.arctan2(wdir[1], wdir[0])) + 180.) % 360.
        src = f"{self.mode} search on {'+'.join(wphases)}, from {from_deg:.1f} deg"
        if wphases == phases:  # wind and fit on the same samples: one grid fit
            return self._annotate(self._grid_fit(wdir, phases, src=src))
        rw = self._grid_fit(wdir, wphases, src=src)
        res = self._grid_fit(wdir, phases, wind_speeds=[rw.wind_speed], src=src + f", {rw.wind_speed:.2f} m/s")
        res.wind_speed_std = rw.wind_speed_std
        return self._annotate(res)

    def _annotate(self, res):
        if res is not None:
            res.onboard_from_deg = self.onboard_deg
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
                 tracker=None, on_result=None, log=print):
        self.est = est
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
        if np.all(np.isnan(block[:, self.slices['pos']])) and self.tracker.min_height > 0:
            self.log("WARNING: no pos[2] column: samples on the ground (takeoff without a throw) are not left out")
        self.checked = True

    def _col(self, block, g):
        return Units.to_si(g, block[:, self.slices[g]], self.units)

    def feed(self, block):
        if len(block) == 0:
            return
        if not self.checked:
            self._check_columns(block)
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
            # accSmooth is PT2-filtered onboard; the other channels get the same PT2 (same lag)
            pt2 = np.full(_NCH, self.units.acc_lpf_hz)
            pt2[_CH['acc']] = 0.
            self.bank = FilterBank([self.filter_hz] * _NCH, self.fs, pt2_hz=pt2)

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
        z = self._col(block, "pos")[:, 0]
        labels, trigger = self.tracker.label(t, fc_phase, tt, motor, speed, z)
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
        if not self.final_done and self.est.count.sum() > 0:
            self.log(f"{reason}: no fit was triggered, fitting on everything so far")
            self._emit("end", self.t_last)
            self.final_done = True
