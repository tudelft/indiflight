"""Checks aero_id against the reference implementations (PC only: needs scipy and support/LogAnalysis on
the path, plus indiflight_log_tools).

  python test_aero_id.py LOG.BFL [--wind N E D]      # a SIL log, with its true wind

1. filters.FilterBank == scipy sosfilt (initial state sosfilt_zi) + Signal.dot()
2. the fit at one grid point == dense weighted least squares over all samples, with the aero regressors
   of tailsitter_id.aero_fit
3. the fit with the wind speed and phi grids and the refinement ends at the minimum of the exact cost
Checks 2 and 3 use the signals the pipeline produced from the log, so they test the algebra, not the
filtering. For the accuracy against a simulation's true parameters, see sim_aero_id.py.
"""

import argparse
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "LogAnalysis"))

import aero_id  # noqa: E402,F401
from aero_id import model as M  # noqa: E402
from aero_id import units as Units  # noqa: E402
from aero_id.filters import FilterBank  # noqa: E402
from aero_id.phases import PHASES  # noqa: E402
from aero_id.pipeline import Estimator, Pipeline  # noqa: E402
from aero_id.source import BflSource  # noqa: E402

fails = []


def check(name, a, b, rtol):
    a, b = np.asarray(a, float), np.asarray(b, float)
    ok = np.isfinite(a) & np.isfinite(b)
    err = np.max(np.abs(a[ok] - b[ok]) / (np.abs(b[ok]).max() + 1e-300)) if ok.any() else 0.
    same_nan = np.array_equal(np.isfinite(a), np.isfinite(b))
    status = "ok" if err <= rtol and same_nan else "FAIL"
    if status == "FAIL":
        fails.append(name)
    print(f"{status:4s} {name:48s} max rel err {err:.2e} (tol {rtol:g}){'' if same_nan else ', NaN pattern differs'}")


def test_filter():
    from scipy.signal import butter, sosfilt, sosfilt_zi
    rng = np.random.default_rng(0)
    fs, N = 250., 2000
    t = np.arange(N) / fs
    x = np.cumsum(rng.normal(size=(N, 3)), axis=0) + 5.
    bank = FilterBank([5., 15., 40.], fs)
    y, yd = bank.run(t[:700], x[:700])  # in two calls: the state carries over
    y2, yd2 = bank.run(t[700:], x[700:])
    y, yd = np.vstack((y, y2)), np.vstack((yd, yd2))
    for c, fc in enumerate([5., 15., 40.]):
        sos = butter(2, fc, "lowpass", fs=fs, output="sos")
        ref, _ = sosfilt(sos, x[:, c], zi=x[0, c] * sosfilt_zi(sos))
        check(f"filter {fc:g} Hz == scipy sosfilt", y[:, c], ref, 1e-10)
        dref = np.diff(ref) * fs
        check(f"derivative {fc:g} Hz == Signal.dot()", yd[1:, c], dref, 1e-8)

    # firmware PT2 (pt2FilterGain, common/filter.c) before the Butterworth, on the channels other than accSmooth
    from scipy.signal import lfilter
    bank = FilterBank([10.] * 2, fs, pt2_hz=[50., 0.])
    y, _ = bank.run(t, x[:, :2])
    rc = 1. / (2. * 1.553773974 * np.pi * 50.)  # the firmware's formula, written out
    k = (1. / fs) / (rc + 1. / fs)
    p = x[:, 0]
    for _ in range(2):  # two PT1 stages y[n] = y[n-1] + k (x[n] - y[n-1]), starting at x[0]
        p = lfilter([k], [1., k - 1.], p, zi=[(1. - k) * x[0, 0]])[0]
    sos = butter(2, 10., "lowpass", fs=fs, output="sos")
    check("PT2 50 Hz + Butterworth == firmware PT1 x 2 + sosfilt", y[:, 0], sosfilt(sos, p, zi=x[0, 0] * sosfilt_zi(sos))[0], 1e-10)
    check("pt2_hz 0 passes through", y[:, 1], sosfilt(sos, x[:, 1], zi=x[0, 1] * sosfilt_zi(sos))[0], 1e-10)


def capture(log_path, cfg, wind):
    """Run the pipeline (mode fixed) and return the samples it buffered: labels, signals, the estimator."""
    est = Estimator(cfg, mode="fixed", wind=tuple(wind[:2]), log=lambda *a: None)
    names = Pipeline(est, Units.Units()).names
    src = BflSource(log_path, names)
    pipe = Pipeline(est, Units.Units.from_header(src.params), log=lambda *a: None)
    for block in src:
        pipe.feed(block)
    labels = np.concatenate([lab.astype(int) for lab, _ in est.buffer])
    sig = {k: np.concatenate([s[k] for _, s in est.buffer]).astype(float) for k in est.KEYS}
    return labels, sig, est


def dense(cfg, sig, wdir, Vw, phi, d0):
    """Dense regressor (N, 6, P) of the model and the outputs (N, 6), written out from the docs."""
    from tailsitter_id import aero_fit
    names = M.act_param_names(cfg.imu_offset)
    n = len(sig['O'])
    O, w, d = sig['O'], sig['w'], sig['d']
    A = np.zeros((n, 6, len(names) + len(aero_fit.PARAM_NAMES)))
    vals = {}
    for m in range(2):
        vals.update({f"w2_{m}": w[:, m] ** 2, f"w2d_{m}": w[:, m] ** 2 * d[:, m], f"dd_{m}": sig['dd'][:, m],
                     f"ddd_{m}": sig['ddd'][:, m], f"wdot_{m}": sig['wdot'][:, m], f"pw_{m}": O[:, 0] * w[:, m],
                     f"qw_{m}": O[:, 1] * w[:, m], f"rw_{m}": O[:, 2] * w[:, m]})
    for k, nm in enumerate(names):
        if nm.startswith("r_imu"):
            continue
        row, term = nm.split("_", 1)
        A[:, M.ROWS.index(row), k] = vals[term]
    if cfg.imu_offset:
        k0 = names.index("r_imu_x")
        for j in range(3):
            e = np.zeros(3)
            e[j] = 1.
            A[:, :3, k0 + j] = cfg.mass * (np.cross(sig['Odot'], e) + np.cross(O, np.cross(O, e)))
    q = sig['q'] / np.linalg.norm(sig['q'], axis=1, keepdims=True)
    wdir = np.asarray(wdir, float) / np.linalg.norm(wdir)
    vB = M.quat_rotate_inv(q, sig['v'] - Vw * wdir[None])
    A[:, :, len(names):] = aero_fit.aero_regressors(vB, O, d, d0, phi=phi)
    I = np.asarray(cfg.inertia)
    y = np.hstack((cfg.mass * sig['acc'], sig['Odot'] * I + np.cross(O, O * I)))
    return A, y


def test_fit(log_path, wind):
    from tailsitter_id import aero_fit
    wdir = tuple(np.asarray(wind) / np.linalg.norm(wind))
    Vw, phi, d0 = float(np.linalg.norm(wind)), 0.33, (-0.36, -0.15)
    cfg = M.FitConfig(wind_speeds=np.array([Vw]), phi_grid=np.array([phi]), d0=d0)
    labels, sig, est = capture(log_path, cfg, np.asarray(wind, float))
    sel = np.isin(labels, [PHASES.index(p) for p in cfg.phases])
    sig = {k: v[sel] for k, v in sig.items()}
    res = est._from_buffer(cfg, np.asarray(wdir, float)).solve()  # the statistics at one grid point
    A, y = dense(cfg, sig, wdir, Vw, phi, np.array(d0))
    N = len(y)
    # weights: 1/std of the outputs, then 1/RMS of that fit's residual
    w1 = 1. / y.std(axis=0)
    th1 = np.linalg.lstsq((A * w1[None, :, None]).reshape(-1, A.shape[2]), (y * w1).ravel(), rcond=None)[0]
    wts = 1. / np.sqrt(np.mean((y - A @ th1) ** 2, axis=0))
    check("fit: row weights == 1/RMS of the first pass", res.weights, wts, 1e-6)
    th = np.linalg.lstsq((A * wts[None, :, None]).reshape(-1, A.shape[2]), (y * wts).ravel(), rcond=None)[0]
    na = len(res.act_names)
    check("fit: actuation == dense lstsq", res.theta_act, th[:na], 1e-6)
    check("fit: aero == dense lstsq (aero_fit regressors)", res.theta_aero, th[na:], 1e-6)
    e = y - A @ th
    r2 = 1. - e.var(axis=0) / y.var(axis=0)
    check("fit: R^2 == dense", res.r2, r2, 1e-6)
    print(f"     {N} samples, Cxu {res.theta_aero[0]:.5e}, Czu {res.theta_aero[1]:.5e}")

    # grid, parabolas and refinement end at the minimum of the exact cost
    cfg_g = M.FitConfig(d0=d0)
    est_g = Estimator(cfg_g, mode="global", refine=2, log=lambda *a: None)
    est_g.fs = 250.
    for a in range(0, N, 1024):
        est_g.add(np.full(min(1024, N - a), PHASES.index("waypoints")), {k: v[a:a + 1024] for k, v in sig.items()})
    rg = est_g._grid_fit(np.asarray(wdir, float), ["waypoints"])
    dv, dp = 0.02, 0.01  # finer than the last refinement level (0.03 m/s, 0.0125)
    cfg_x = M.FitConfig(wind_speeds=rg.wind_speed + dv * np.array([-1., 0., 1.]),
                        phi_grid=rg.phi + dp * np.array([-1., 0., 1.]), d0=d0)
    st_x = M.Statistics(cfg_x, wind_dir=np.asarray(wdir))
    for a in range(0, N, 1024):
        st_x.add(np.full(min(1024, N - a), PHASES.index("waypoints")), {k: v[a:a + 1024] for k, v in sig.items()})
    C, _, _ = st_x.scan(weights=rg.weights)
    best = np.unravel_index(int(np.argmin(C)), C.shape)
    ok = best == (1, 1)
    print(f"{'ok' if ok else 'FAIL':4s} fit: grid + refinement (Vw {rg.wind_speed:.3f}, phi {rg.phi:.3f}) is the minimum of the exact cost "
          f"+-{dv} m/s, +-{dp} (best at {best})")
    if not ok:
        fails.append("grid minimum")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("log")
    p.add_argument("--wind", nargs=3, type=float, default=[0., 3., 0.])
    args = p.parse_args()
    test_filter()
    test_fit(args.log, args.wind)
    print("\nFAILED: " + ", ".join(fails) if fails else "\nall checks passed")
    sys.exit(1 if fails else 0)
