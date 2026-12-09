"""Run and compare INDI motor paths with motorModelSim.py (needs pandas, and the
indiflight_log_tools in support/LogAnalysis). One command runs every
configuration and seed in parallel and prints the table:

    python support/simulation/motorModelSimAnalysis.py OUTDIR [--build] \\
        [--lib obj/main/indiflight_MOCKUP.so] [--only 1-ol 2-ol-ab ...] \\
        [--seeds 0 1 2] [-j 16] [--no-run] [-- extra motorModelSim args]

--build first runs  make TARGET=MOCKUP PROFILE=HexDemo_post_fix.
Each run writes OUTDIR/<config>-s<seed>/ (eeprom, blackbox log, truth.npz) and
<config>-s<seed>.log. The table (mean +- std over seeds) is also written to
OUTDIR/results.md, the per-seed values to OUTDIR/results.csv.

Configurations (CONFIGS below). Everything else is the profile, i.e. the
nullspace excitation as set in HexDemo_post_fix. The learned omegaMax is used
(learner_hardcode_max_rpm = 0, omegaMax = a + b as written by the learner).
  ab        learner_mode_act = 3: a and b keep learning after the query
  rpm-wmax  rpm loop, gain K / omegaMax          (learner_rpm_slope_est = LOG)
  rpm-model rpm loop, gain K / s(d), model slope  (MODEL)
  rpm-est   rpm loop, gain K / (alpha s(d)), alpha estimated (ON)

Metrics, over the waypoint phase (first position step to the end of the last
step, tSteps .. tSteps + nSteps * stepS):
  vel      RMS velocity error |vel - velSp| [m/s] (controller's estimate)
  velT     the same with the true velocity of the sim [m/s]
  pos      RMS position error to the setpoint [m]
  rate     RMS rate error gyroSp - gyro [rad/s]
  alpha    RMS angular acceleration error alphaSp - alpha [rad/s^2]
  chat     RMS of the motor commands d above 20 Hz (actuator chatter)
  rpmErr   RMS of omegaSp - omega [rad/s], only meaningful with the rpm loop
  sMod     median |slope / true slope - 1| of rpmSlope (model)
  sEst     median |slope / true slope - 1| of rpmSlopeEst (estimator)
  wmax     learned omegaMax = a + b (as written to the profile) / true wmax
  tauMs    learned motor time constant [ms]
  tQuery   time the query was done (rpmSlope > 0) [s], must be < tSteps
"""
import sys, os, subprocess, itertools
import numpy as np
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
sys.path.insert(0, os.path.join(ROOT, "support/LogAnalysis/indiflight_log_tools"))
sys.path.insert(0, os.path.join(ROOT, "support/simulation"))

PROFILE_NAME = "HexDemo_post_fix"
PROFILE = os.path.join(ROOT, f"configs/profiles/{PROFILE_NAME}.txt")
LIB = os.path.join(ROOT, "obj/main/indiflight_MOCKUP.so")


def indi(*cmds):
    """set in INDI profiles 0 and 2 (the learned one, active after the query)"""
    out = []
    for p in (0, 2):
        out.append(f"indiprofile {p}")
        out += [f"set {c}" for c in cmds]
    return out


COMMON = ["set learner_hardcode_max_rpm = 0"]  # learned (extrapolated) omegaMax = a + b
NOAB = ["set learner_mode_act = 2"]  # probing only
AB = ["set learner_mode_act = 3"]  # probing + a, b in flight after the query
OL = indi("indi_use_rpm_ctl = 0")
RPM = indi("indi_use_rpm_ctl = 1")


def slope(mode):
    return [f"set learner_rpm_slope_est = {mode}"]


CONFIGS = {
    "1-ol":           COMMON + OL + NOAB + slope("LOG"),
    "2-ol-ab":        COMMON + OL + AB + slope("LOG"),
    "3-rpm-wmax":     COMMON + RPM + NOAB + slope("LOG"),
    "4-rpm-wmax-ab":  COMMON + RPM + AB + slope("LOG"),
    "5-rpm-model":    COMMON + RPM + NOAB + slope("MODEL"),
    "6-rpm-model-ab": COMMON + RPM + AB + slope("MODEL"),
    "7-rpm-est":      COMMON + RPM + NOAB + slope("ON"),
    "8-rpm-est-ab":   COMMON + RPM + AB + slope("ON"),
}

KEYS = ["vel", "velT", "pos", "rate", "alpha", "chat", "rpmErr", "sMod", "sEst", "wmax", "tauMs", "tQuery"]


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
    t1 = t0 + float(tr["nSteps"]) * float(tr["stepS"])
    w = (t >= t0) & (t <= t1)
    res = {}
    res["tEnd"] = t[-1]
    if t[-1] < t1 - 0.1:
        raise RuntimeError(f"log ends at {t[-1]:.1f} s, before the end of the waypoints ({t1:.1f} s)")

    vSp = np.stack([d[f"velSp[{i}]"].to_numpy() for i in range(3)], 1)
    vel = np.stack([d[f"vel[{i}]"].to_numpy() for i in range(3)], 1)
    res["vel"] = rms(np.linalg.norm((vel - vSp)[w], axis=1))
    if "vI" in tr:
        vTrue = np.stack([np.interp(t, tr["t"], tr["vI"][:, i]) for i in range(3)], 1)
        res["velT"] = rms(np.linalg.norm((vTrue - vSp)[w], axis=1))
    pos = np.stack([d[f"pos[{i}]"] - d[f"posSp[{i}]"] for i in range(3)], 1)[w]
    res["pos"] = rms(np.linalg.norm(pos, axis=1))
    rate = np.stack([d[f"gyroSp[{i}]"] - d[f"gyroADC[{i}]"] for i in range(3)], 1)[w]
    res["rate"] = rms(np.linalg.norm(rate, axis=1))
    alpha = np.stack([d[f"alphaSp[{i}]"] - d[f"alpha[{i}]"] for i in range(3)], 1)[w]
    res["alpha"] = rms(np.linalg.norm(alpha, axis=1))

    fs = 1. / np.median(np.diff(t))
    b, a = butter(2, 20. / (fs / 2.), "high")
    D = np.stack([d[f"d[{i}]"].to_numpy() for i in range(6)], 1)
    res["chat"] = rms(filtfilt(b, a, D, axis=0)[w])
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
    # the learner hands the model slope to INDI once the query is done
    done = d["rpmSlope[0]"].to_numpy() > 0 if "rpmSlope[0]" in d else np.zeros_like(t, bool)
    res["tQuery"] = float(t[np.argmax(done)]) if done.any() else np.nan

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


def table(results, seeds):
    """markdown table, mean (+- std over seeds)"""
    multi = len(seeds) > 1
    head = "| config | n | " + " | ".join(KEYS) + " |"
    lines = [head, "|" + "---|" * (len(KEYS) + 2)]
    for name, rs in results.items():
        cells = []
        for k in KEYS:
            x = np.array([r.get(k, np.nan) for r in rs], dtype=float)
            if np.all(np.isnan(x)):
                cells.append("-")
            elif multi:
                cells.append(f"{np.nanmean(x):.3f} ± {np.nanstd(x):.3f}")
            else:
                cells.append(f"{np.nanmean(x):.3f}")
        lines.append(f"| {name} | {len(rs)} | " + " | ".join(cells) + " |")
    return "\n".join(lines)


if __name__ == "__main__":
    p = ArgumentParser()
    p.add_argument("outdir")
    p.add_argument("--lib", default=LIB, help="MOCKUP library")
    p.add_argument("--build", action="store_true", help=f"build the MOCKUP library with PROFILE={PROFILE_NAME} first")
    p.add_argument("--only", nargs="*", default=None, help="configurations to run, default all")
    p.add_argument("--seeds", nargs="*", type=int, default=[0, 1, 2])
    p.add_argument("-j", type=int, default=8)
    p.add_argument("--no-run", action="store_true", help="only analyse existing runs")
    p.add_argument("--tag", default="", help="appended to the run directory names")
    args, extra = p.parse_known_args()
    extra = [e for e in extra if e != "--"]
    names = args.only if args.only else list(CONFIGS)
    outdir = os.path.abspath(args.outdir)
    lib = os.path.abspath(args.lib)

    if args.build and not args.no_run:
        subprocess.run(["make", "TARGET=MOCKUP", f"PROFILE={PROFILE_NAME}", "YES=y", f"-j{os.cpu_count()}"],
                       cwd=ROOT, check=True)

    jobs = []
    for name, seed in itertools.product(names, args.seeds):
        out = os.path.join(outdir, f"{name}{args.tag}-s{seed}")
        jobs.append((name, seed, out, CONFIGS[name]))

    if not args.no_run:
        os.makedirs(outdir, exist_ok=True)
        with ThreadPoolExecutor(args.j) as ex:
            rcs = list(ex.map(lambda j: runOne(lib, j[3], j[2], extra + ["--seed", str(j[1])]), jobs))
        for j, rc in zip(jobs, rcs):
            if rc:
                print(f"{j[0]} seed {j[1]}: exit {rc}, see {j[2]}.log")

    results, rows = {}, []
    for name, seed, out, _ in jobs:
        try:
            r = analyse(out)
        except Exception as e:
            print(f"{name} seed {seed}: analysis failed: {e}")
            continue
        results.setdefault(name, []).append(r)
        rows.append([name, seed] + [r.get(k, np.nan) for k in KEYS])
        if r["tQuery"] != r["tQuery"] or r["tQuery"] > float(np.load(os.path.join(out, "truth.npz"))["tSteps"]):
            print(f"{name} seed {seed}: warning, query not done before the first step (tQuery {r['tQuery']})")

    md = table(results, args.seeds)
    print(md)
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, f"results{args.tag}.md"), "w") as f:
        f.write(f"seeds {args.seeds}, motorModelSim args {extra}\n\n" + md + "\n")
    with open(os.path.join(outdir, f"results{args.tag}.csv"), "w") as f:
        f.write("config,seed," + ",".join(KEYS) + "\n")
        for row in rows:
            f.write(f"{row[0]},{row[1]}," + ",".join(f"{x:.5g}" for x in row[2:]) + "\n")
