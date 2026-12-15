"""Primer: samples of another flight with known zero wind (prober and recovery flown indoors) that go into
the fit of every flight (`--prime`).

In free flight the controller makes most of the moment excitation itself, as a reaction to gusts and noise, so
the moment actuation comes out biased (towards zero). The learner's prober excites the actuators open loop.
A primer puts such samples, with their airspeed = ground speed, into the fit:

- `joint`: the primer samples are added to the flight's samples, everything is fitted together.
- `fix` (default): the moment actuation terms (rows Mx, My, Mz: rotors w^2 and w^2 d, servo rate and
  acceleration, rotor acceleration, gyroscopic terms) are fitted from the primer alone and fixed in the
  flight's fit; so is d0 (from them). Fitted from the flight's samples alone: the forces, the IMU offset, Phi
  (incl. the moment damping), the elevon freestream terms Ce_m, Ce_n, wind and phi. The primer samples are
  not in the flight's fit: in the SIL their high body rates (throw recovery) pulled phi from 0.32 to 0.19 and
  the wind by 5 %.

Which samples (`--prime-phases`, default auto): the learner query's probing and recovery if the primer has
them, else all its flight samples (a hover flown by hand with stick excitation is all 'launch'; ground
contact is left out as in the flight, `--min-height`).

Moment R^2 of the flight's fit with the fixed terms can be low or negative for two reasons: the primer does
not fit the flight, or gusts dominate (the controller cancels them, the angular acceleration stays small, and
the model's control moments end up against the gusts in the residual; a fit on the flight alone shrinks the
control terms instead). DarkO 2, 2026-12-03 flight 2 with a hand flown indoor hover (2026-12-14): roll arm
0.05-0.07 m from the flight alone against 0.12-0.14 m from the primer and 0.106 m in the INDI profile;
elevon terms 5-10 x smaller. Not settled which.

A primer is a .BFL (needs indiflight_log_tools, every log of the file) or the .npz that `--prime-save` wrote
from one (numpy only, for the companion).
"""

import numpy as np

from .model import ROWS, FitConfig
from .phases import PHASES, PhaseTracker

MOMENT_ROWS = ("Mx_", "My_", "Mz_")
PRIME_MODES = ("fix", "joint")


def load_prime(path, phases, make_pipeline, default_units, units_from_header, log=print, batch=64, min_height=0.3):
    """Labels and signals of the primer samples in `phases` (calm = 1). make_pipeline(est, units, tracker) gives
    a Pipeline that feeds `est`; the samples are taken from it, log by log."""
    if path.endswith(".npz"):
        z = np.load(path)
        labels = z["labels"]
        sig = {k: z[k] for k in z.files if k != "labels"}
        names_in = [PHASES[p] for p in np.unique(labels)]
        log(f"primer {path}: {len(labels)} samples ({', '.join(names_in)})")
        return labels, sig
    from .source import BflSource, count_logs
    names = make_pipeline(_Capture(), default_units, PhaseTracker(min_height=min_height)).names
    keep = list(range(len(PHASES))) if phases is None else [PHASES.index(p) for p in phases]
    labs, sigs = [], []
    for i in range(1, max(count_logs(path), 1) + 1):
        src = BflSource(path, names, batch=batch, log_id=i)
        units = units_from_header(src.params)
        cap = _Capture()
        pipe = make_pipeline(cap, units, PhaseTracker(min_height=min_height))
        for block in src:
            if len(block):
                pipe.feed(block)
        lab, sig = cap.labels(), cap.signals()
        sel = np.isin(lab, keep)
        labs.append(lab[sel])
        sigs.append({k: v[sel] for k, v in sig.items()})
    labels = np.concatenate(labs) if labs else np.zeros(0, np.int8)
    sig = {k: np.concatenate([s[k] for s in sigs]) for k in sigs[0]} if sigs else {}
    if phases is None:  # auto: the prober and its recovery if there are any, else every flight sample
        probe = np.isin(labels, [PHASES.index("probing"), PHASES.index("recovery")])
        if probe.any():
            labels, sig = labels[probe], {k: v[probe] for k, v in sig.items()}
    if len(labels):
        sig["calm"] = np.ones(len(labels))
    counts = ", ".join(f"{PHASES[p]} {int(np.sum(labels == p))}" for p in np.unique(labels))
    log(f"primer {path}: {len(labels)} samples ({counts or 'none in ' + ','.join(phases or ['any phase'])})")
    return labels, sig


def save_prime(path, labels, sig):
    np.savez_compressed(path, labels=np.asarray(labels, np.int8), **{k: np.asarray(v) for k, v in sig.items()})


class _Capture:
    """Stands in for the Estimator while a primer log is fed: keeps the labelled samples, never fits."""
    KEYS = ("t", "O", "Odot", "acc", "w", "wdot", "d", "dd", "ddd", "q", "v")

    def __init__(self):
        self.fs = None
        self.cfg = FitConfig()
        self.count = np.zeros(len(PHASES), dtype=np.int64)
        self._lab, self._sig = [], []

    def reset(self):
        pass

    def observe(self, *a, **k):
        pass

    def add(self, labels, s):
        keep = labels >= 0
        for p in np.unique(labels[keep]):
            self.count[p] += int(np.sum(labels == p))
        self._lab.append(labels[keep].astype(np.int8))
        self._sig.append({k: np.asarray(s[k])[keep] for k in self.KEYS})

    def solve(self):
        return None

    def labels(self):
        return np.concatenate(self._lab) if self._lab else np.zeros(0, np.int8)

    def signals(self):
        return {k: np.concatenate([s[k] for s in self._sig]) for k in self.KEYS} if self._sig else {}


def fit_prime(cfg, labels, sig, refine=2):
    """Fit on the primer alone (no wind; phi from cfg.phi_grid, refined). Returns the FitResult or None."""
    from dataclasses import replace
    from .pipeline import Estimator
    c = replace(cfg, wind_speeds=np.array([0.]), fixed=None, phases=set(PHASES[p] for p in np.unique(labels)))
    est = Estimator(c, mode="fixed", wind=(0., 0.), refine=refine, log=lambda *a: None)
    est.add(np.asarray(labels).astype(int), {k: np.asarray(v, float) for k, v in sig.items()})
    return est.solve()


# the control terms of the moments: if these are poorly determined, the primer has too little excitation
KEY_TERMS = ("Mx_w2_0", "Mx_w2_1", "My_w2d_0", "My_w2d_1", "Mz_w2d_0", "Mz_w2d_1")
KEY_MAX_REL_STD = 0.03


def check_prime(res, log=print):
    """Logs the key control terms of a primer fit with their relative std; False if any is above
    KEY_MAX_REL_STD (in the SIL: 0.2-0.7 % with a throw and the prober, 3-38 % for a calm hover, whose fixed
    terms then gave negative moment R^2 in the flight)."""
    th = dict(zip(res.act_names, res.theta_act))
    sd = dict(zip(res.act_names, res.theta_act_std))
    rel = {k: sd[k] / abs(th[k]) if th[k] else np.inf for k in KEY_TERMS}
    log("  key control terms: " + ", ".join(f"{k} {th[k]:+.3e} ({100 * rel[k]:.1f} %)" for k in KEY_TERMS))
    bad = [k for k in KEY_TERMS if not rel[k] <= KEY_MAX_REL_STD]
    if bad:
        log(f"WARNING: the primer determines {', '.join(bad)} poorly (std above {100 * KEY_MAX_REL_STD:.0f} %): "
            "too little excitation? With --prime-mode fix its errors go straight into the flight's moment fit")
    return not bad


def moment_actuation(res):
    """{name: value} of the moment rows' actuation terms of a fit (the parameters `fix` freezes)."""
    return {n: float(v) for n, v in zip(res.act_names, res.theta_act) if n.startswith(MOMENT_ROWS) and np.isfinite(v)}


__all__ = ["load_prime", "save_prime", "fit_prime", "moment_actuation", "PRIME_MODES", "ROWS"]
