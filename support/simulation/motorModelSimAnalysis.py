"""Run and compare configurations of motorModelSim.py (needs pandas, and the
indiflight_log_tools in support/LogAnalysis).

    python support/simulation/motorModelSimAnalysis.py OUTDIR \\
        --lib base=obj/base.so --lib new=obj/main/indiflight_MOCKUP.so \\
        [--only NAME ...] [--seeds 0 1] [-j 8] [-- extra motorModelSim args]

Configurations are in CONFIGS below: (library, cli commands). Metrics, from
the first position step to the end:
  pos      RMS position error to the setpoint [m]
  rate     RMS rate error gyroSp - gyro [rad/s]
  alpha    RMS angular acceleration error alphaSp - alpha [rad/s^2]
  chat     RMS of the motor commands d above 20 Hz (actuator chatter)
  rpmErr   RMS of omegaSp - omega [rad/s], only meaningful with the rpm loop
  sMod     median |slope / true slope - 1| of rpmSlope (model)
  sEst     median |slope / true slope - 1| of rpmSlopeEst (estimator)
  wmax     learned omegaMax = a + b (as written to the profile) / true wmax
  tauMs    learned motor time constant [ms]
"""
import sys, os, subprocess, itertools
import numpy as np
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
sys.path.insert(0, os.path.join(ROOT, "support/LogAnalysis/indiflight_log_tools"))
sys.path.insert(0, os.path.join(ROOT, "support/simulation"))

PROFILE = os.path.join(ROOT, "configs/profiles/HexDemo_post_fix.txt")


def indi(*cmds):
    """set in INDI profiles 0 and 2 (the learned one, active after the query)"""
    out = []
    for p in (0, 2):
        out.append(f"indiprofile {p}")
        out += [f"set {c}" for c in cmds]
    return out


COMMON = ["set learner_hardcode_max_rpm = 0"]  # learned (extrapolated) omegaMax = a + b
RPM = indi("indi_use_rpm_ctl = 1")
AB = ["set learner_mode_act = 3"]  # probing + a, b in flight after the query
EST = ["set learner_rpm_slope_est = ON"]
F20 = indi("indi_rpm_ctl_lpf_hz = 20")

CONFIGS = {
    # baselines: reference commit (open loop; rpm loop with gain K / omegaMax)
    "base-ol":        ("base", COMMON),
    "base-rpm":       ("base", COMMON + RPM),
    # open loop, a and b learned in flight after the query
    "ol-ab":          ("new", COMMON + AB),
    # rpm loop gain K / s(d): learned model slope, or with the estimated scale
    "rpm-model":      ("new", COMMON + RPM + ["set learner_rpm_slope_est = MODEL"]),
    "rpm-est":        ("new", COMMON + RPM + EST),
    "rpm-est-ab":     ("new", COMMON + RPM + AB + EST),
    # rpm loop filter H_tau_f at 20 Hz instead of the profile's 10 Hz
    "base-rpm-f20":   ("base", COMMON + RPM + F20),
    "rpm-model-f20":  ("new", COMMON + RPM + F20 + ["set learner_rpm_slope_est = MODEL"]),
    "rpm-est-f20":    ("new", COMMON + RPM + F20 + EST),
    "rpm-est-ab-f20": ("new", COMMON + RPM + F20 + AB + EST),
}


def runOne(lib, cli, outdir, extra):
    cmd = [sys.executable, os.path.join(ROOT, "support/simulation/motorModelSim.py"), "run",
           lib, PROFILE, outdir] + sum([["--cli", c] for c in cli], []) + extra
    with open(os.path.join(outdir + ".log"), "w") as f:
        r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)
    return r.returncode


def rms(x):
    x = np.asarray(x, dtype=float)
    return float(np.sqrt(np.nanmean(x**2)))


def analyse(outdir):
    from indiflight_log_tools import IndiflightLog
    import logging
    logging.disable(logging.INFO)
    from motorModelSim import trueSlope, OMEGA_MAX, K_ESC
    from scipy.signal import butter, filtfilt

    tr = np.load(os.path.join(outdir, "truth.npz"))
    logs = sorted(os.listdir(os.path.join(outdir, "logs-mockup")))
    L = IndiflightLog(os.path.join(outdir, "logs-mockup", logs[-1]), resetTime=False)
    d = L.data
    t = d["timeS"].to_numpy()
    t0 = float(tr["tSteps"])
    w = t >= t0
    res = {}
    res["tEnd"] = t[-1]
    pos = np.stack([d[f"pos[{i}]"] - d[f"posSp[{i}]"] for i in range(3)], 1)[w]
    res["pos"] = rms(np.linalg.norm(pos, axis=1))
    rate = np.stack([d[f"gyroSp[{i}]"] - d[f"gyroADC[{i}]"] for i in range(3)], 1)[w]
    res["rate"] = rms(np.linalg.norm(rate, axis=1))
    alpha = np.stack([d[f"alphaSp[{i}]"] - d[f"alpha[{i}]"] for i in range(3)], 1)[w]
    res["alpha"] = rms(np.linalg.norm(alpha, axis=1))

    fs = 1. / np.median(np.diff(t))
    b, a = butter(2, 20. / (fs / 2.), "high")
    D = np.stack([d[f"d[{i}]"].to_numpy() for i in range(6)], 1)
    res["chat"] = rms(filtfilt(b, a, D[w], axis=0))
    om = np.stack([d[f"omegaUnfiltered[{i}]"].to_numpy() for i in range(6)], 1)
    sp = np.stack([d[f"omegaSp[{i}]"].to_numpy() for i in range(6)], 1)
    res["rpmErr"] = rms((sp - om)[w])

    # slopes against the true motor (battery factor from the sim)
    v = np.interp(t, tr["t"], tr["v"])
    dF = np.stack([d[f"rpmCmd_f[{i}]"].to_numpy() for i in range(6)], 1)
    kESC = float(tr["kESC"]) if "kESC" in tr else K_ESC
    sTrue = trueSlope(dF, v[:, None], kESC)
    for key, col in (("sMod", "rpmSlope"), ("sEst", "rpmSlopeEst")):
        if f"{col}[0]" in d:
            s = np.stack([d[f"{col}[{i}]"].to_numpy() for i in range(6)], 1)
            m = w[:, None] & (s > 0) & (dF > 0.15)
            res[key] = float(np.median(np.abs(s[m] / sTrue[m] - 1.))) if m.any() else np.nan
        else:
            res[key] = np.nan

    # learned motor model at the end (motor_N_rls_x raw = rad/s for a, b, c)
    # (median over the last second: the last decoded row can be zeros)
    def last(col):
        x = d[col].to_numpy()[t > t[-1] - 1.]
        x = x[x != 0]
        return float(np.median(x)) if len(x) else np.nan
    if "motor_0_rls_x[0]" in d:
        ab = np.mean([last(f"motor_{i}_rls_x[0]") + last(f"motor_{i}_rls_x[1]") for i in range(6)])
        res["wmax"] = ab / OMEGA_MAX
        res["tauMs"] = np.mean([last(f"motor_{i}_rls_x[3]") for i in range(6)]) * 0.1
    return res


if __name__ == "__main__":
    p = ArgumentParser()
    p.add_argument("outdir")
    p.add_argument("--lib", action="append", default=[], help="name=path")
    p.add_argument("--only", nargs="*", default=None)
    p.add_argument("--seeds", nargs="*", type=int, default=[0])
    p.add_argument("-j", type=int, default=8)
    p.add_argument("--no-run", action="store_true")
    p.add_argument("--tag", default="")
    args, extra = p.parse_known_args()
    extra = [e for e in extra if e != "--"]
    libs = dict(l.split("=", 1) for l in args.lib)
    names = args.only if args.only else list(CONFIGS)

    jobs = []
    for name, seed in itertools.product(names, args.seeds):
        lib, cli = CONFIGS[name]
        out = os.path.join(os.path.abspath(args.outdir), f"{name}{args.tag}-s{seed}")
        jobs.append((name, seed, out, os.path.abspath(libs[lib]), cli))

    if not args.no_run:
        os.makedirs(args.outdir, exist_ok=True)
        with ThreadPoolExecutor(args.j) as ex:
            rcs = list(ex.map(lambda j: runOne(j[3], j[4], j[2], extra + ["--seed", str(j[1])]), jobs))
        for j, rc in zip(jobs, rcs):
            if rc:
                print(f"{j[0]} seed {j[1]}: exit {rc}, see {j[2]}.log")

    keys = ["pos", "rate", "alpha", "chat", "rpmErr", "sMod", "sEst", "wmax", "tauMs", "tEnd"]
    print(f"{'config':<16}{'seed':>5}" + "".join(f"{k:>9}" for k in keys))
    results = {}
    for name, seed, out, _, _ in jobs:
        try:
            r = analyse(out)
        except Exception as e:
            print(f"{name:<16}{seed:>5}  failed: {e}")
            continue
        results.setdefault(name, []).append(r)
        print(f"{name:<16}{seed:>5}" + "".join(f"{r.get(k, np.nan):>9.3f}" for k in keys))
    if len(args.seeds) > 1:
        print("\nmean over seeds")
        print(f"{'config':<16}{'n':>5}" + "".join(f"{k:>9}" for k in keys))
        for name, rs in results.items():
            print(f"{name:<16}{len(rs):>5}" + "".join(f"{np.nanmean([r.get(k, np.nan) for r in rs]):>9.3f}" for k in keys))
