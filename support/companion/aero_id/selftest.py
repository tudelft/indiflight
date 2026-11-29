"""Self test of aero_id that needs only python3 and numpy, so it also runs on the companion after a deploy.

  python3 selftest.py            # from this directory, or from the build directory

1. Joint fit on synthetic samples made with the model itself (known actuation, Phi, phi, d0, and a
   wind of known direction and unknown speed): the fit must recover all of them. The regressors
   here are written out independently of model.py.
2. Smoke test of the whole live path: a synthetic flight as bbstream_cli CSV through a pipe into
   `python3 -m aero_id`. Checks that a final fit comes out at the end of the waypoints, and prints
   the time per second of flight (what matters on the Pi).
"""

import json
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import aero_id  # noqa: E402,F401  (sets the BLAS thread count before numpy)
import numpy as np  # noqa: E402

from aero_id import model as J  # noqa: E402
from aero_id.model import AERO_NAMES, PHI_ENTRIES, quat_rotate_inv  # noqa: E402
from aero_id.phases import PHASES  # noqa: E402
from aero_id.pipeline import Estimator  # noqa: E402

fails = []


def check(name, ok, info=""):
    print(f"{'ok' if ok else 'FAIL':4s} {name}{': ' + info if info else ''}")
    if not ok:
        fails.append(name)


# true model (aero: support/simulation/windSpinTailsitterSim.py)
MASS, INERTIA = 0.564, np.array([5.73e-3, 1.35e-3, 5.43e-3])
PHI_TRUE, D0_TRUE = 0.33, np.array([-0.36, -0.15])
AERO_TRUE = dict(Cxu=3.106e-1, Czu=4.148e-2, Cyv=3.603e-2, Czw=4.465e-2, Cmu=-1.613e-4, Clv=1.355e-3,
                 Cnv=-3.538e-3, Cmw=1.951e-4, Clp=8.290e-4, Cnp=7.494e-4, Cmq=4.093e-4, Cnr=2.790e-3,
                 Ce_m=2.0e-3, Ce_n=-1.0e-3)
WIND_DIR, WIND_SPEED = np.array([0.6, 0.8, 0.]), 2.7


def true_actuation(rng):
    names = J.act_param_names(True)
    th = {n: rng.normal() * 1e-7 for n in names}
    for r in J.ROWS:
        for t in ("dd", "ddd", "wdot", "pw", "qw", "rw"):
            for m in range(2):
                if f"{r}_{t}_{m}" in th:
                    th[f"{r}_{t}_{m}"] = rng.normal() * 1e-4
    th.update(r_imu_x=-0.036, r_imu_y=-0.004, r_imu_z=0.006)
    for m in range(2):  # pitch actuation without thrust-only moment, so d0 'auto' is exact
        th[f"My_w2d_{m}"] = -2e-8
        th[f"My_w2_{m}"] = 2e-8 * D0_TRUE[m]
    return th


def model_outputs(th, s, wind):
    """[m acc, I Odot + O x I O] of the model, written out independently of model.py."""
    w, d, O = s['w'], s['d'], s['O']
    n = len(w)
    FM = np.zeros((n, 6))
    for r, rn in enumerate(J.ROWS):
        for m in range(2):
            FM[:, r] += th[f"{rn}_w2_{m}"] * w[:, m] ** 2 + th[f"{rn}_w2d_{m}"] * w[:, m] ** 2 * d[:, m]
            for t, x in (("dd", s['dd'][:, m]), ("ddd", s['ddd'][:, m]), ("wdot", s['wdot'][:, m]),
                         ("pw", O[:, 0] * w[:, m]), ("qw", O[:, 1] * w[:, m]), ("rw", O[:, 2] * w[:, m])):
                FM[:, r] += th.get(f"{rn}_{t}_{m}", 0.) * x
    q = s['q'] / np.linalg.norm(s['q'], axis=1, keepdims=True)
    vB = quat_rotate_inv(q, s['v'] - wind[None])
    eta = np.sqrt(np.sum(vB ** 2, axis=1) + PHI_TRUE * np.sum(O ** 2, axis=1))
    Phi = np.zeros((6, 6))
    for name, (i, j) in PHI_ENTRIES.items():
        Phi[i, j] = Phi[j, i] = AERO_TRUE[name]
    FM += -eta[:, None] * (np.hstack((vB, O)) @ Phi.T)
    dd = d - D0_TRUE[None]
    FM[:, 4] += -eta * vB[:, 2] * AERO_TRUE['Ce_m'] * (dd[:, 0] + dd[:, 1])
    FM[:, 5] += -eta * vB[:, 2] * AERO_TRUE['Ce_n'] * (dd[:, 0] - dd[:, 1])
    return FM


def synthetic_samples(rng, n, th):
    s = dict(O=rng.normal(0, 0.6, (n, 3)), w=rng.uniform(500, 1300, (n, 2)), wdot=rng.normal(0, 300, (n, 2)),
             d=rng.uniform(-0.6, 0.4, (n, 2)), dd=rng.normal(0, 2, (n, 2)), ddd=rng.normal(0, 40, (n, 2)),
             q=rng.normal(size=(n, 4)), v=rng.normal(0, 4, (n, 3)))
    s['q'] /= np.linalg.norm(s['q'], axis=1, keepdims=True)
    FM = model_outputs(th, s, WIND_SPEED * WIND_DIR)
    O = s['O']
    s['Odot'] = (FM[:, 3:] - np.cross(O, O * INERTIA)) / INERTIA
    r = np.array([th['r_imu_x'], th['r_imu_y'], th['r_imu_z']])
    s['acc'] = FM[:, :3] / MASS + np.cross(s['Odot'], r) + np.cross(O, np.cross(O, r))
    return s


def test_joint_synthetic():
    rng = np.random.default_rng(1)
    th = true_actuation(rng)
    cfg = J.FitConfig(wind_speeds=J.parse_grid("0:6:0.5"), phi_grid=J.parse_grid("0:0.8:0.2"), d0="auto",
                      mass=MASS, inertia=tuple(INERTIA))
    est = Estimator(cfg, wind_dir=tuple(WIND_DIR), refine=3, log=lambda *a: None)
    est.fs = 250.
    n = 6000
    s = synthetic_samples(rng, n, th)
    labels = np.where(np.arange(n) < n // 2, PHASES.index("spin"), PHASES.index("waypoints"))
    t0 = time.perf_counter()
    for a in range(0, n, 64):
        est.add(labels[a:a + 64], {k: v[a:a + 64] for k, v in s.items()})
    t_add = time.perf_counter() - t0
    t0 = time.perf_counter()
    res = est.solve()
    t_solve = time.perf_counter() - t0
    print(f"     {n} samples added in {t_add:.2f} s ({t_add / n * 250:.3f} s per s of flight at 250 Hz), "
          f"solve incl. refinement {t_solve:.2f} s")
    check("wind speed", abs(res.wind_speed - WIND_SPEED) < 0.01, f"{res.wind_speed:.4f} (true {WIND_SPEED})")
    check("phi", abs(res.phi - PHI_TRUE) < 0.01, f"{res.phi:.4f} (true {PHI_TRUE})")
    check("d0 auto", np.allclose(res.d0, D0_TRUE, atol=2e-3), f"{np.round(res.d0, 4)} (true {D0_TRUE})")
    aero = dict(zip(AERO_NAMES, res.theta_aero))
    err = {k: abs(aero[k] / v - 1.) for k, v in AERO_TRUE.items()}
    worst = max(err, key=err.get)
    check("aero parameters within 1 %", err[worst] < 0.01, f"worst {worst} {100 * err[worst]:.2f} %, "
          f"Cxu {100 * err['Cxu']:.3f} %, Czu {100 * err['Czu']:.3f} %")
    act = dict(zip(res.act_names, res.theta_act))
    rel = max(abs(act[k] - v) / (abs(v) + 1e-12) for k, v in th.items() if abs(v) > 0)
    check("actuation parameters within 2 %", rel < 0.02, f"worst {100 * rel:.2f} %")
    check("R^2 = 1 (noise free)", np.all(res.r2 > 0.9999), np.array2string(res.r2, precision=5))

    # phase selection: from the statistics of one phase alone
    res_w = est.stats.solve(phases={"waypoints"})
    check("phase subset solves", res_w is not None and res_w.n == n - n // 2, f"{res_w.n} samples")

    # wind direction search around an onboard estimate 6 deg off; a fixed wind speed overrides all estimation
    true_from = (np.degrees(np.arctan2(WIND_DIR[1], WIND_DIR[0])) + 180.) % 360.
    for name, kw in (("direction search, onboard estimate 6 deg off", {}),
                     ("--wind-speed 2.5 fixes the wind (no search)", dict(wind_speed=2.5))):
        est_d = Estimator(cfg, wind_dir="log", refine=2, log=lambda *a: None, **kw)
        est_d.fs = 250.
        est_d.observe(np.array([10. * (true_from + 6.)]), np.array([6.]))
        for a in range(0, n, 1024):
            est_d.add(labels[a:a + 1024], {k: v[a:a + 1024] for k, v in s.items()})
        rd = est_d.solve()
        err = np.degrees(np.arccos(np.clip(np.dot(rd.wind_dir, WIND_DIR), -1., 1.)))
        if kw:
            ok = abs(err - 6.) < 0.01 and rd.wind_speed == 2.5
        else:
            ok = err < 0.5 and abs(rd.wind_speed - WIND_SPEED) < 0.02
        check(name, ok, f"direction error {err:.2f} deg, speed {rd.wind_speed:.3f}")


def synthetic_csv(path, seconds=60., fs=250.):
    """A synthetic flight in bbstream_cli's CSV columns and raw units (acc_1G 2048, no high resolution)."""
    rng = np.random.default_rng(2)
    n = int(seconds * fs)
    t = np.arange(n) / fs
    sm = lambda f, a: a * np.sin(2 * np.pi * f * t + rng.uniform(0, 6.3))
    gyro = np.column_stack([sm(0.3, 0.4) + sm(1.1, 0.2) for _ in range(3)])
    acc = np.column_stack([sm(0.2, 1.) + sm(0.9, 0.5), sm(0.25, 1.), -9.81 + sm(0.4, 1.)])
    omega = np.column_stack([900 + sm(0.5, 150) + sm(2., 30) for _ in range(2)])
    servo = np.column_stack([-0.2 + sm(0.7, 0.3) for _ in range(2)])
    ang = sm(0.05, 1.)
    quat = np.column_stack([np.cos(ang / 2), np.zeros(n), np.zeros(n), np.sin(ang / 2)])
    vel = np.column_stack([sm(0.1, 3.), sm(0.12, 3.), sm(0.3, 0.3)])
    phase = np.full(n, 1 << 9, dtype=int)                                 # armed
    phase[(t > 2) & (t < 3)] |= (2 + 1) << 3                              # probing
    tt = ((t > 5) & (t < 20)).astype(int)                                 # spin
    phase[(t > 20) & (t < seconds - 8)] |= 1 << 11                        # waypoints
    hover = t > seconds - 8
    vel[hover] *= 0.01
    gyro[hover] *= 0.01
    wind_state = np.where(t > 15, 6, 1)
    cols = ["loopIteration", "time"] + [f"gyroADCafterRpm[{i}]" for i in range(3)] + \
           [f"accADCafterRpm[{i}]" for i in range(3)] + [f"omegaUnfiltered[{i}]" for i in range(2)] + \
           [f"servo_feedback[{i}]" for i in range(2)] + [f"quat[{i}]" for i in range(4)] + \
           [f"vel[{i}]" for i in range(3)] + [f"motor[{i}]" for i in range(2)] + \
           ["fc_phase", "tt_active", "wind_dir", "wind_state"]
    raw = np.column_stack([np.arange(n), (t * 1e6).astype(np.int64), np.degrees(gyro), acc / 9.80665 * 2048, omega,
                           np.degrees(servo) * 100, quat * 8127, vel * 100, np.full((n, 2), 1000), phase, tt,
                           np.full(n, 2700), wind_state])
    with open(path, "w") as f:
        f.write(", ".join(cols) + "\n")
        for row in np.rint(raw).astype(np.int64):
            f.write(",".join(map(str, row)) + "\n")
    return seconds


def test_live_path():
    with tempfile.TemporaryDirectory() as tmp:
        csv = os.path.join(tmp, "flight.csv")
        out = os.path.join(tmp, "fits.jsonl")
        seconds = synthetic_csv(csv)
        env = dict(os.environ, PYTHONPATH=HERE + os.pathsep + os.environ.get("PYTHONPATH", ""))
        t0 = time.perf_counter()
        with open(csv) as f:
            p = subprocess.run([sys.executable, "-m", "aero_id", "--csv", "-", "--out", out, "--quiet",
                                "--update-every", "10", "--no-dir-search"], stdin=f, env=env, capture_output=True, text=True, timeout=600)
        dt = time.perf_counter() - t0
        recs = [json.loads(line) for line in open(out)] if os.path.exists(out) else []
        kinds = [r["kind"] for r in recs]
        check("live path: runs", p.returncode == 0, p.stderr.strip()[-500:] if p.returncode else "")
        check("live path: updates during the waypoints, then the final fit", "final" in kinds and "update" in kinds,
              ", ".join(kinds))
        if recs:
            r = recs[-1]
            check("live path: wind direction from the stream (from 270 deg)",
                  r["wind_dir"] is not None and np.allclose(r["wind_dir"], [0., 1., 0.], atol=1e-6), str(r["wind_dir"]))
        print(f"     {seconds:.0f} s of synthetic flight in {dt:.1f} s wall time ({dt / seconds:.3f} s per s of flight, "
              "including the Python start)")


if __name__ == "__main__":
    print(f"numpy {np.__version__}, python {sys.version.split()[0]}")
    test_joint_synthetic()
    test_live_path()
    print("\nFAILED: " + ", ".join(fails) if fails else "\nall checks passed")
    sys.exit(1 if fails else 0)
