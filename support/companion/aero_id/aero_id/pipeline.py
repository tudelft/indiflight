"""Streaming pipeline: raw rows -> SI -> filter -> phases -> Estimator -> fits.

Rows are processed in blocks and forgotten. The Estimator keeps a buffer of the filtered samples
(about 50 kB per second of flight), from which the fit is computed.
"""

import time
from dataclasses import replace

import numpy as np

from . import units as Units
from .filters import FilterBank
from .model import Statistics
from .phases import ARMED_BIT, PHASES, PhaseTracker

# filtered channels
_CH = dict(O=slice(0, 3), acc=slice(3, 6), w=slice(6, 8), d=slice(8, 10), q=slice(10, 14), v=slice(14, 17))
_NCH = 17
_GROUPS = ("gyro", "acc", "omega", "servo", "quat", "vel")


MODES = ("global", "spin", "fixed", "direction")
WIND_SAMPLING = 1      # wind_state bits (flight/wind_estimator.h): spin samples are being taken
WIND_VALID = 2 | 4     # the fit of either spin direction is valid


def wind_dir_from_deg(from_deg):
    """Wind direction (deg, where the wind comes FROM, NED) -> unit vector the air moves TO."""
    a = np.radians(from_deg)
    return np.array([-np.cos(a), -np.sin(a), 0.])


class Estimator:
    """The sample buffer, the wind and the fit, in one of four modes (`mode`):

    global   Wind direction searched globally (every 30 deg, then parabola steps) and wind speed
             (grid, refined) on all fit phases.
    spin     As global, but the wind (direction and speed) from the spin phase alone (all fit phases if
             there was no spin).
    fixed    The wind is `wind` (N, E): neither direction nor speed is estimated.
    direction  The wind direction is not searched: it is `wind_from_deg` (where the wind comes FROM)
             if given, else the onboard estimate (`observe()`: `wind_dir`, `wind_state`), locked once it
             is valid and the spin sampling has stopped (at the latest when the waypoints start). The
             speed and phi are found as in global. From the lock on, the statistics of the coarse
             speed x phi grid are built live (the samples from before the lock are caught up a few
             chunks per block), so the fit only computes the refinement levels from the buffer.
             Without a valid onboard estimate by the fit: global search. With `max_dir_change` (deg),
             a local search around the locked direction at the fit (parabola steps of 4 and 1.5 deg,
             each step rebuilds a coarse speed grid from the buffer); if it moves the direction by more
             than 0.5 deg, the coarse grid is rebuilt from the buffer as well.

    During the flight the labelled, filtered samples only go into the buffer. Everything else happens at
    the fit, from the buffer: the wind, then phi on all fit phases (grid, `refine` levels of finer grids
    around the best point, then one exact fit at the vertex).
    """
    KEYS = ("O", "Odot", "acc", "w", "wdot", "d", "dd", "ddd", "q", "v")

    def __init__(self, cfg, mode="direction", wind=None, refine=2, log=print, wind_from_deg=None, catchup=4,
                 max_dir_change=None):
        if mode not in MODES:
            raise ValueError(f"mode {mode!r}, choose from {MODES}")
        if mode == "fixed" and wind is None:
            raise ValueError("mode 'fixed' needs the wind")
        self.wind_from_deg = wind_from_deg
        self.catchup = catchup  # direction mode: buffered blocks caught up per add() after the lock
        self.max_dir_change = max_dir_change  # direction mode: local search around the lock (deg), None: off
        self.cfg = cfg
        self.mode = mode
        self.wind = None if wind is None else np.array([wind[0], wind[1], 0.], dtype=float)
        self.refine = refine
        self.log = log
        self.fs = None
        self.prime = []  # primer samples (set_prime()): put back into the buffer at every reset
        self.reset()

    def set_prime(self, labels, sig):
        """Primer samples (e.g. prober and recovery flown indoors, from load_prime()): they go into every fit,
        before the flight's own samples; samples with sig['calm'] = 1 have no wind (airspeed = ground speed)."""
        labels = np.asarray(labels, dtype=np.int8)
        n = len(labels)
        sig = dict(sig)
        sig.setdefault('calm', np.ones(n))
        self.prime = [self._entry(labels, sig)] if n else []
        self.reset()

    def reset(self):
        self.buffer = []
        self.buffered = 0
        self.count = np.zeros(len(PHASES), dtype=np.int64)
        # direction mode
        self.onboard_deg = None   # latest valid onboard estimate (from, deg)
        self.lock_deg = None      # locked direction (from, deg) and its source
        self.lock_src = None
        self.live = None          # Statistics of the coarse grid along the locked direction
        self.backlog = []         # buffer entries from before the lock, not yet in self.live
        self.drift_warned = False
        for entry in self.prime:
            self._append(entry)
        if self.mode == "direction" and self.wind_from_deg is not None:
            self._lock(self.wind_from_deg, "--wind-dir", quiet=True)

    # --- direction mode: lock, live statistics ---------------------------------------------------

    def observe(self, wind_dir, wind_state, waypoints=False):
        """The onboard wind estimate of a block (wind_dir: from, 0.1 deg; wind_state bits). Locks the
        direction once it is valid and the spin sampling has stopped, or at the start of the waypoints."""
        if self.mode != "direction" or self.wind_from_deg is not None:
            return
        wind_dir, wind_state = np.asarray(wind_dir, float), np.asarray(wind_state, float)
        st = np.nan_to_num(wind_state).astype(int)
        ok = np.isfinite(wind_dir) & np.isfinite(wind_state) & ((st & WIND_VALID) != 0)
        if not ok.any():
            if waypoints and self.lock_deg is None and not self.drift_warned:
                self.log("WARNING: waypoints started without a valid onboard wind estimate: no lock, "
                         "the wind direction will be searched at the fit")
                self.drift_warned = True
            return
        k = int(np.flatnonzero(ok)[-1])
        self.onboard_deg = float(wind_dir[k]) / 10.
        if self.lock_deg is None:
            if (st[k] & WIND_SAMPLING) == 0 or waypoints:
                why = "spin sampling stopped" if (st[k] & WIND_SAMPLING) == 0 else "waypoints started"
                self._lock(self.onboard_deg, f"onboard estimate ({why})")
        elif not self.drift_warned and abs((self.onboard_deg - self.lock_deg + 180.) % 360. - 180.) > 2.:
            self.log(f"WARNING: the onboard wind estimate moved to {self.onboard_deg:.1f} deg after the lock at "
                     f"{self.lock_deg:.1f} deg; the lock is kept")
            self.drift_warned = True

    def _lock(self, from_deg, src, quiet=False):
        self.lock_deg, self.lock_src = float(from_deg), src
        self.live = Statistics(self.cfg, wind_dir=wind_dir_from_deg(from_deg))
        self.backlog = list(self.buffer)
        if not quiet:
                self.log(f"wind direction locked: from {from_deg:.1f} deg ({src}), "
                         f"{self.buffered} buffered samples to catch up")

    def _live_add(self, lab, sig):
        self.live.add(lab.astype(int), {k: v.astype(float) for k, v in sig.items()})

    def _catch_up(self, n=None):
        n = len(self.backlog) if n is None else n
        for lab, sig in self.backlog[:n]:
            self._live_add(lab, sig)
        del self.backlog[:n]

    # --- buffer ----------------------------------------------------------------------------------

    def _entry(self, labels, s):
        """A buffer entry: the signals in float32; the time 't' (only for the plots, nan if not given) in float64,
        float32 would round it to ms; 'calm' (1: no wind, a primer flown indoors; default 0)."""
        n = len(labels)
        s = dict(s)
        s.setdefault('t', np.full(n, np.nan))
        s.setdefault('calm', np.zeros(n))
        return (np.asarray(labels).astype(np.int8),
                {k: np.asarray(s[k]).astype(np.float64 if k == "t" else np.float32) for k in self.KEYS + ("t", "calm")})

    def _append(self, entry):
        lab = entry[0]
        for p in np.unique(lab):
            self.count[p] += int(np.sum(lab == p))
        self.buffer.append(entry)
        self.buffered += len(lab)

    def add(self, labels, s):
        keep = labels >= 0
        if not keep.any():
            return
        entry = self._entry(labels[keep], {k: v[keep] for k, v in s.items() if k in self.KEYS + ("t", "calm")})
        self._append(entry)
        if self.live is not None:  # same float32 values as the buffer: identical to a rebuild from it
            self._live_add(*entry)
            self._catch_up(min(self.catchup, len(self.backlog)))

    def _buffer_chunks(self, ch=1024):
        """The buffer in chunks of ch samples (bounds the temporary grid arrays, G x ch x 15 doubles)."""
        if not self.buffer:
            return
        if len(self.buffer) > 1:  # merge once, so that chunks are long
            labs = np.concatenate([lab for lab, _ in self.buffer])
            sig = {k: np.concatenate([s[k] for _, s in self.buffer]) for k in self.buffer[0][1]}
            self.buffer = [(labs, sig)]
        labs, sig = self.buffer[0]
        for a in range(0, len(labs), ch):
            yield labs[a:a + ch].astype(int), {k: v[a:a + ch].astype(float) for k, v in sig.items()}

    def samples(self):
        """All buffered samples: labels (N,) and the signals (float32; 't' float64 if it was given)."""
        if not self.buffer:
            return np.zeros(0, dtype=np.int8), {}
        for _ in self._buffer_chunks(ch=1 << 62):  # merges the buffer
            break
        return self.buffer[0]

    def _from_buffer(self, cfg, wdir, phases=None):
        """Statistics from the buffer; only the samples of `phases` (default: all)."""
        st = Statistics(cfg, wind_dir=wdir)
        keep = None if phases is None else np.array([PHASES.index(p) for p in phases])
        for lab, sig in self._buffer_chunks():
            if keep is not None:
                lab = np.where(np.isin(lab, keep), lab, -1)
            st.add(lab, sig)
        return st

    # --- wind direction search ---------------------------------------------------------------------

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
        psi, c0, v, n = self._step_direction(float(psis[k]), cv[k][0], cv[k][2], phases, w, 2. * np.pi / n_dirs)
        n += n_dirs + 1
        if v < 0.5:
            self.log(f"wind direction search: speed {v:.2f} m/s too low to tell a direction "
                     f"({n} evaluations in {time.perf_counter() - t0:.1f} s)")
            return None
        self.log(f"wind direction search on {'+'.join(sorted(phases))}: from {(np.degrees(psi) + 180.) % 360.:.1f} deg, "
                 f"about {v:.1f} m/s, {n} evaluations in {time.perf_counter() - t0:.1f} s")
        return np.array([np.cos(psi), np.sin(psi), 0.])

    def _step_direction(self, psi0, c0, v, phases, w, limit):
        """Parabola steps of 4 and 1.5 deg from psi0 (cost c0, speed v), at most `limit` (rad) away.
        Returns (psi, cost, speed, evaluations)."""
        psi, n = psi0, 0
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
        return psi, c0, v, n

    def _local_direction(self, from_deg, phases):
        """direction mode with max_dir_change: local search around the locked direction (from, deg).
        Returns the direction (from, deg); the locked one if the wind is too weak to tell."""
        t0 = time.perf_counter()
        psi0 = float(np.arctan2(*wind_dir_from_deg(from_deg)[1::-1]))
        c0, w, v = self._dir_cost(psi0, phases, None)
        psi, _, v, n = self._step_direction(psi0, c0, v, phases, w, np.radians(self.max_dir_change))
        n += 1
        if v < 0.5:
            self.log(f"local wind direction search: speed {v:.2f} m/s too low to tell a direction, "
                     f"kept the lock ({n} evaluations in {time.perf_counter() - t0:.1f} s)")
            return from_deg
        to_deg = (np.degrees(psi) + 180.) % 360.
        dd = (to_deg - from_deg + 180.) % 360. - 180.
        self.log(f"local wind direction search: from {to_deg:.1f} deg ({dd:+.1f} from the lock), about {v:.1f} m/s, "
                 f"{n} evaluations in {time.perf_counter() - t0:.1f} s")
        if abs(abs(dd) - self.max_dir_change) < 1e-6:
            self.log("WARNING: the local wind direction search stopped at --max-dir-change")
        return to_deg

    # --- grid fit (wind speed x phi) -------------------------------------------------------------------

    def _grid_fit(self, wdir, phases, wind_speeds=None, src=None, coarse_stats=None):
        """From the buffer: the cost on the grid (wind speeds x phi), its minimum from a quadratic through
        the best point's 3 x 3 neighbourhood, then `refine` levels of 3 x 3 grids around that minimum with
        4 times finer steps, and finally the fit exactly at the last minimum. Grid axes with one value stay
        fixed."""
        cfg = replace(self.cfg, phases=set(phases))
        speeds = np.atleast_1d(np.asarray(cfg.wind_speeds if wind_speeds is None else wind_speeds, float))
        phis = np.asarray(cfg.phi_grid, float)
        hv, hp = _step(speeds), _step(phis)
        weights, coarse = None, None
        for level in range(self.refine + 1):
            st = coarse_stats if (level == 0 and coarse_stats is not None) else \
                self._from_buffer(replace(cfg, wind_speeds=speeds, phi_grid=phis), wdir, phases)
            r = st.solve(phases=phases, wind_source=src, weights=weights)
            if r is None:
                return None
            if coarse is None:
                coarse, weights = r, r.weights
            (V, P), Hinv = _vertex(speeds, phis, r.cost_grid)
            hv, hp = hv / 4., hp / 4.
            if level < self.refine:
                speeds = np.unique(np.clip(V + hv * np.array([-1., 0., 1.]), 0., None)) if hv else speeds
                phis = np.unique(np.clip(P + hp * np.array([-1., 0., 1.]), 0., None)) if hp else phis
        res = self._from_buffer(replace(cfg, wind_speeds=np.array([V]), phi_grid=np.array([P])), wdir, phases).solve(
            wind_source=src, weights=weights)
        # std of Vw and phi from the curvature of the cost (cost_grid is per sample) at the last level
        sd = np.sqrt(np.clip(2. * res.s2 * np.diag(Hinv) / res.n, 0., None))
        res.wind_speed_std, res.phi_std = float(sd[0]), float(sd[1])
        res.cost_grid, res.grid_Vw, res.grid_phi = coarse.cost_grid, coarse.grid_Vw, coarse.grid_phi
        return res

    # --- solve -----------------------------------------------------------------------------------

    def solve(self):
        """Fit with what has come in so far."""
        phases = [p for p in PHASES if p in self.cfg.phases and self.count[PHASES.index(p)]]
        if not phases:
            return None
        if self.mode == "fixed":
            V = float(np.linalg.norm(self.wind))
            src = f"fixed by --wind ({self.wind[0]:g}, {self.wind[1]:g})"
            return self._grid_fit(self.wind / V if V > 0 else None, phases, wind_speeds=[V], src=src)

        if self.mode == "direction":
            if self.live is not None:
                self._catch_up()
                src = f"direction from {self.lock_deg:.1f} deg, {self.lock_src}"
                from_deg = self.lock_deg
                if self.max_dir_change:
                    from_deg = self._local_direction(self.lock_deg, phases)
                    src += f", local search: from {from_deg:.1f} deg"
                # the live coarse grid only holds for the locked direction: else rebuilt from the buffer
                same = abs((from_deg - self.lock_deg + 180.) % 360. - 180.) <= 0.5
                if self.max_dir_change and same:
                    src += " (within 0.5 deg: lock kept)"
                return self._grid_fit(wind_dir_from_deg(from_deg if not same else self.lock_deg), phases,
                                      coarse_stats=self.live if same else None, src=src)
            self.log("WARNING: no valid onboard wind estimate: global direction search")

        wphases = phases
        if self.mode == "spin":
            if self.count[PHASES.index("spin")]:
                wphases = ["spin"]
            else:
                self.log("WARNING: no spin phase: wind from all fit phases")
        wdir = self._search_direction(wphases)
        if wdir is None:
            return self._grid_fit(None, phases, wind_speeds=[0.],
                                  src="too little wind to tell a direction: airspeed = ground speed")
        from_deg = (np.degrees(np.arctan2(wdir[1], wdir[0])) + 180.) % 360.
        src = f"{self.mode} search on {'+'.join(wphases)}, from {from_deg:.1f} deg"
        if wphases == phases:  # wind and fit on the same samples: one grid fit
            return self._grid_fit(wdir, phases, src=src)
        rw = self._grid_fit(wdir, wphases, src=src)
        res = self._grid_fit(wdir, phases, wind_speeds=[rw.wind_speed], src=src + f", {rw.wind_speed:.2f} m/s")
        res.wind_speed_std = rw.wind_speed_std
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


def _vertex(x, y, C):
    """Minimum of the cost C (len(x), len(y)) near its best node: a quadratic in both axes through the
    node's 3 x 3 neighbourhood (wind speed and phi are correlated, so parabolas per axis miss the valley
    floor), or a parabola along an axis with 3 or more values. Stays within the neighbourhood.
    Returns ((x, y), inverse Hessian (2, 2), NaN where unknown)."""
    i, j = np.unravel_index(int(np.argmin(C)), C.shape)
    (xv, _), cx = _parabola(x, C[:, j], i)
    (yv, _), cy = _parabola(y, C[i, :], j)
    Hinv = np.diag([1. / cx if cx else np.nan, 1. / cy if cy else np.nan])
    if len(x) < 3 or len(y) < 3:
        return (xv, yv), Hinv
    a, b = min(max(i, 1), len(x) - 2), min(max(j, 1), len(y) - 2)
    X, Y = np.meshgrid(x[a - 1:a + 2], y[b - 1:b + 2], indexing="ij")
    X, Y, c = X.ravel(), Y.ravel(), C[a - 1:a + 2, b - 1:b + 2].ravel()
    x0, y0 = x[a], y[b]  # centred, for the conditioning
    A = np.column_stack([np.ones(9), X - x0, Y - y0, (X - x0) ** 2, (X - x0) * (Y - y0), (Y - y0) ** 2])
    _, gx, gy, hxx, hxy, hyy = np.linalg.lstsq(A, c, rcond=None)[0]
    H = np.array([[2. * hxx, hxy], [hxy, 2. * hyy]])
    if np.any(np.linalg.eigvalsh(H) <= 0):
        return (xv, yv), Hinv
    v = np.array([x0, y0]) - np.linalg.solve(H, [gx, gy])
    return (float(np.clip(v[0], x[a - 1], x[a + 1])), float(np.clip(v[1], y[b - 1], y[b + 1]))), np.linalg.inv(H)


def _step(grid):
    g = np.asarray(grid, dtype=float)
    return float(np.min(np.diff(g))) if len(g) > 1 else 0.


class Pipeline:
    def __init__(self, est, units, filter_hz=10., fs=None, warmup_s=0.5, gap_s=0.05,
                 tracker=None, on_result=None, uplink=None, log=print):
        self.est = est
        self.uplink = uplink  # uplink.Uplink: gets the FC's acks from the stream
        self.units = units
        self.filter_hz = filter_hz
        self.fs = fs
        self.warmup_s = warmup_s
        self.gap_s = gap_s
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
        self.used_at_final = None  # samples of the fitted phases at the final fit
        self.post_done = False   # the post fit of this log is done
        self.armed_prev = False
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

        s = dict(t=t, O=y[:, _CH['O']], Odot=yd[:, _CH['O']], acc=y[:, _CH['acc']], w=y[:, _CH['w']],
                 wdot=yd[:, _CH['w']], d=y[:, _CH['d']], dd=yd[:, _CH['d']], ddd=ydd[:, _CH['d']],
                 q=y[:, _CH['q']], v=y[:, _CH['v']])
        fc_phase = np.nan_to_num(block[:, self.slices['fc_phase']][:, 0])
        tt = np.nan_to_num(block[:, self.slices['tt_active']][:, 0])
        motor = self._col(block, "motor").max(axis=1)
        speed = np.linalg.norm(s['v'], axis=1)
        z = self._col(block, "pos")[:, 0]
        labels, trigger = self.tracker.label(t, fc_phase, tt, motor, speed, z)
        labels[~valid] = -1
        self.est.observe(block[:, self.slices['wind_dir']][:, 0], block[:, self.slices['wind_state']][:, 0],
                         waypoints=bool(np.any(labels == PHASES.index("waypoints"))))

        if trigger is not None and not self.final_done:
            k = trigger + 1
            self.est.add(labels[:k], {a: v[:k] for a, v in s.items()})
            self._emit("final", t[trigger])
            self.final_done = True
            self.used_at_final = self._used()
            self.est.add(labels[k:], {a: v[k:] for a, v in s.items()})
        else:
            self.est.add(labels, s)
        self.rows += n
        self.t_last = t[-1]
        # disarm in the stream (if the log has disarmed rows at all; else the stream pauses, see pause())
        if self.tracker.has_fc_phase:
            armed = (fc_phase.astype(int) & ARMED_BIT) != 0
            prev = np.concatenate(([self.armed_prev], armed[:-1]))
            fall = np.flatnonzero(prev & ~armed)
            self.armed_prev = bool(armed[-1])
            if len(fall):
                self._post(t[fall[0]], "disarmed")

    def solve(self):
        t0 = time.perf_counter()
        res = self.est.solve()
        return res, (time.perf_counter() - t0) * 1e3

    def _emit(self, kind, t):
        res, ms = self.solve()
        if res is None:
            self.log(f"[{kind}] t = {t:.2f} s: too few samples to fit")
            return
        self.on_result(kind, t, res, ms)

    def _used(self):
        return int(sum(self.est.count[PHASES.index(p)] for p in self.est.cfg.phases))

    def _post(self, t, reason):
        """After the final fit (which was uplinked) the samples keep coming in; the fit on all of them
        is 'post', once per log, when it ends (disarm, the stream pauses or ends, a new log). Never uplinked."""
        after = self._used() - self.used_at_final if self.used_at_final is not None else 0
        if self.final_done and not self.post_done and after > 0:
            self.log(f"{reason}: fit on everything, {after} samples after the final fit")
            self._emit("post", t)
            self.post_done = True

    def pause(self):
        """The stream has paused (no rows for a while): the log has ended, most likely at disarm."""
        if self.t_last is not None:
            self._post(self.t_last, "stream paused")

    def end(self, reason="end of stream"):
        if not self.final_done and self.est.count.sum() > 0:
            self.log(f"{reason}: no fit was triggered, fitting on everything so far")
            self._emit("end", self.t_last)
            self.final_done = True
        else:
            self._post(self.t_last, reason)
