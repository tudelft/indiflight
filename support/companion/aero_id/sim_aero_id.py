"""End-to-end check of aero_id against the true model of the SIL simulation.

For each wind: fly support/simulation/windSpinTailsitterSim.py (throw, learner probing, spin, waypoint
plan, as windWaypointCampaign.py), cut its blackbox log into the serial packets the firmware sends
(blackbox_serial_packets), decode them with bbstream_cli and pipe its CSV into `python -m aero_id`,
exactly as on the companion. Then compare the final fit with the simulated craft: the lift terms
Cxu (Phi 0,0) and Czu (Phi 2,0) first, the wind speed, phi, d0 and the rest of Phi.

  make TARGET=MOCKUP PROFILE=DarkO_ThrowToHover YES=y      # repo root
  make -C support/companion/bbstream                       # bbstream_cli
  python support/companion/aero_id/sim_aero_id.py --winds "0,3,0;2,2,0;-3,0,0;0,-1.5,0" --jobs 4

The wind direction search starts at the onboard wind estimator's direction in the stream; the wind
speed comes from the fit. Needs the simulation's Python requirements.
"""

import argparse
import json
import os
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(HERE, ".."))
from blackbox_packets import PAYLOAD_MAX, encode_packet  # noqa: E402

# the simulated craft, support/simulation/windSpinTailsitterSim.py (keep in sync)
TRUE_PHI = 3.297e-1
TRUE_PHI_MATRIX = np.array([
    [+3.106e-01, 0, +4.148e-02, 0, -1.613e-04, 0],
    [0, +3.603e-02, 0, +1.355e-03, 0, -3.538e-03],
    [+4.148e-02, 0, +4.465e-02, 0, +1.951e-04, 0],
    [0, +1.355e-03, 0, +8.290e-04, 0, +7.494e-04],
    [-1.613e-04, 0, +1.951e-04, 0, +4.093e-04, 0],
    [0, -3.538e-03, 0, +7.494e-04, 0, +2.790e-03]])
TRUE_D0 = np.array([-3.618e-01, -1.540e-01])
TRUE_R_IMU = np.array([-3.580e-02, -3.827e-03, +5.630e-03])  # IMU(r=...) of the sim
PHI_NAMES = {"Cxu": (0, 0), "Czu": (0, 2), "Cyv": (1, 1), "Czw": (2, 2), "Cmu": (0, 4), "Clv": (1, 3),
             "Cnv": (1, 5), "Cmw": (2, 4), "Clp": (3, 3), "Cnp": (3, 5), "Cmq": (4, 4), "Cnr": (5, 5),
             "Cyu": (0, 1), "Czv": (1, 2)}  # 0 in the sim


def wind_name(w):
    return "w" + "_".join(f"{v:g}".replace("-", "m").replace(".", "p") for v in w)


def find_bbstream(path):
    for p in [path] if path else [os.path.join(HERE, "..", "bbstream", "obj", "bbstream_cli"),
                                  os.path.join(HERE, "..", "bbstream", "build", "bbstream_cli")]:
        if p and os.path.isfile(p):
            return os.path.abspath(p)
    sys.exit("bbstream_cli not found: make -C support/companion/bbstream, or give --bbstream")


def fly(wind, wd, args):
    """Run the SIL flight, return the path of its log."""
    os.makedirs(wd, exist_ok=True)
    logs = os.path.join(wd, "logs-mockup")
    if os.path.isdir(logs) and os.listdir(logs) and not args.refly:
        return os.path.join(logs, sorted(os.listdir(logs))[-1])
    cmd = [sys.executable, os.path.join(REPO, "support", "simulation", "windSpinTailsitterSim.py"),
           "--sil", os.path.abspath(args.lib), "--sil-profile-txt", os.path.abspath(args.profile),
           *args.sim_args, "--no-vis", "--no-real-time", "--waypoints",
           "--wind", *[str(v) for v in wind], "--waypoint-time", str(args.waypoint_time),
           *[a for s in args.set for a in ("--set", s)]]
    with open(os.path.join(wd, "console.txt"), "w") as f:
        f.write(" ".join(cmd) + "\n")
        f.flush()
        subprocess.run(cmd, cwd=wd, stdout=f, stderr=subprocess.STDOUT, env={**os.environ, "PYTHONUNBUFFERED": "1"})
    found = sorted(os.listdir(logs)) if os.path.isdir(logs) else []
    if not found:
        raise RuntimeError(f"the simulation wrote no log, see {wd}/console.txt")
    return os.path.join(logs, found[-1])


def packetise(log, out):
    data = open(log, "rb").read()
    with open(out, "wb") as f:
        for k, i in enumerate(range(0, len(data), PAYLOAD_MAX)):
            f.write(encode_packet(k & 0xFF, data[i:i + PAYLOAD_MAX]))


def run_aero_id(pkt, wd, bbstream, extra, tag=""):
    """bbstream_cli -f packets | python -m aero_id --csv -, as on the companion."""
    params = os.path.join(wd, "params.csv")
    out = os.path.join(wd, f"fits{tag and '_' + tag}.jsonl")
    if os.path.exists(out):
        os.remove(out)
    env = dict(os.environ, PYTHONPATH=HERE + os.pathsep + os.environ.get("PYTHONPATH", ""))
    t0 = time.perf_counter()
    with open(os.path.join(wd, f"aero_id{tag and '_' + tag}.txt"), "w") as err:
        bbs = subprocess.Popen([bbstream, "-f", pkt, "-o", "/dev/stdout", "-H", params], stdout=subprocess.PIPE,
                               stderr=subprocess.DEVNULL)
        aid = subprocess.run([sys.executable, "-m", "aero_id", "--csv", "-", "--params", params, "--out", out, *extra],
                             stdin=bbs.stdout, stderr=err, env=env)
        bbs.wait()
    dt = time.perf_counter() - t0
    recs = [json.loads(line) for line in open(out)] if os.path.exists(out) else []
    final = [r for r in recs if r["kind"] in ("final", "end")]
    return (final[-1] if final else None), recs, dt, aid.returncode


def one(wind, args, bbstream):
    wd = os.path.join(args.out, wind_name(wind))
    t0 = time.time()
    log = fly(wind, wd, args)
    t_fly = time.time() - t0
    pkt = os.path.join(wd, "stream.pkt")
    packetise(log, pkt)
    extra = args.aero_id_args + (["--wind", str(wind[0]), str(wind[1])] if args.true_wind else [])
    fit, recs, dt, rc = run_aero_id(pkt, wd, bbstream, extra, args.tag)
    return dict(wind=wind, wd=wd, log=log, fit=fit, updates=recs, aero_id_s=dt, fly_s=t_fly, rc=rc)


def rel(a, b):
    return np.nan if a is None or not np.isfinite(b) or b == 0 else 100. * (a / b - 1.)


def report(r, tol):
    wind = np.asarray(r["wind"], float)
    speed = float(np.linalg.norm(wind))
    f = r["fit"]
    print(f"\n=== wind {wind} m/s ({r['wd']}; flight {r['fly_s']:.0f} s, aero_id {r['aero_id_s']:.1f} s wall)")
    if f is None:
        print(f"  NO FIT (aero_id exit code {r['rc']}, see {r['wd']}/aero_id.txt)")
        return False
    a = f["aero"]
    true_dir = wind / speed if speed > 0 else None
    dir_err = (np.degrees(np.arccos(np.clip(np.dot(f["wind_dir"], true_dir), -1, 1)))
               if f.get("wind_dir") and true_dir is not None else np.nan)
    print(f"  samples per phase {f['samples']['per_phase']}, used {f['samples']['used']}")
    if f["wind_speed"] is None:
        print(f"  wind: NOT ESTIMATED, {f['wind_source']}")
    else:
        print(f"  wind: speed {f['wind_speed']:.3f} m/s (true {speed:.3f}, error {f['wind_speed'] - speed:+.3f}), "
              f"direction error {dir_err:.1f} deg ({f['wind_source']})")
    if f.get("onboard_from_deg") is not None and true_dir is not None:
        a_ = np.radians(f["onboard_from_deg"])
        ob = np.degrees(np.arccos(np.clip(np.dot([-np.cos(a_), -np.sin(a_), 0.], true_dir), -1, 1)))
        print(f"  onboard estimate: from {f['onboard_from_deg']:.1f} deg, direction error {ob:.1f} deg")
    print(f"  phi {f['phi']:.3f} (true {TRUE_PHI:.3f}), d0 {np.round(f['d0'], 3)} (true {TRUE_D0}), "
          f"r_imu {np.round([f['actuation'][k] for k in ('r_imu_x', 'r_imu_y', 'r_imu_z')], 4)} (sim {TRUE_R_IMU})")
    print("  R^2 " + ", ".join(f"{k} {v:.3f}" for k, v in f["r2"].items()))
    print(f"  {'':5s} {'true':>11s} {'fit':>11s} {'err %':>7s}")
    for n, (i, j) in PHI_NAMES.items():
        t = TRUE_PHI_MATRIX[i, j]
        line = f"  {n:5s} {t:+11.4e} {a[n]:+11.4e} {rel(a[n], t):+7.1f}"
        print(line + ("   <- lift" if n in ("Cxu", "Czu") else ""))
    ups = [u for u in r["updates"] if u["kind"] == "update"]
    if ups:
        print("  during the waypoints: " + ", ".join(
            f"t {u['t']:.0f} s Cxu {rel(u['aero']['Cxu'], TRUE_PHI_MATRIX[0, 0]):+.1f}% Czu "
            f"{rel(u['aero']['Czu'], TRUE_PHI_MATRIX[0, 2]):+.1f}% Vw "
            f"{u['wind_speed'] if u['wind_speed'] is None else round(u['wind_speed'], 2)}" for u in ups))
    ok = (abs(rel(a["Cxu"], TRUE_PHI_MATRIX[0, 0])) < tol and abs(rel(a["Czu"], TRUE_PHI_MATRIX[0, 2])) < tol
          and f["wind_speed"] is not None and abs(f["wind_speed"] - speed) < 0.05 * max(speed, 1.) + 0.1)
    print(f"  {'PASS' if ok else 'FAIL'}: Cxu and Czu within {tol:g} %, wind speed within 5 % + 0.1 m/s")
    return ok


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--winds", default="0,3,0", help="Winds NED (m/s, air moves to), ';' separated")
    p.add_argument("--out", default=os.path.join(REPO, "obj", "sim_aero_id"), help="Run directories")
    p.add_argument("--jobs", type=int, default=2)
    p.add_argument("--lib", default=os.path.join(REPO, "obj", "main", "indiflight_MOCKUP.so"))
    p.add_argument("--profile", default=os.path.join(REPO, "configs", "profiles", "DarkO_ThrowToHover.txt"))
    p.add_argument("--sim-args", default="--throw --learn",
                   help="Arguments for windSpinTailsitterSim.py (one string), e.g. '--hover-time 20 --spin-dirs none' "
                        "for a ground takeoff, hover and the waypoints, without throw, prober and spin")
    p.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="CLI setting for the sim (repeatable)")
    p.add_argument("--waypoint-time", type=float, default=180.)
    p.add_argument("--refly", action="store_true", help="Fly again even if the run directory has a log")
    p.add_argument("--bbstream", help="bbstream_cli (default: ../bbstream/obj or ../bbstream/build)")
    p.add_argument("--aero-id-args", default="--update-every 20", help="Extra aero_id arguments (one string)")
    p.add_argument("--tag", default="", help="Write fits_TAG.jsonl and aero_id_TAG.txt (several aero_id modes on one log)")
    p.add_argument("--true-wind", action="store_true", help="Give aero_id the simulated wind (--wind N E, mode 4)")
    p.add_argument("--tol", type=float, default=5., help="Pass if Cxu and Czu are within this many percent")
    args = p.parse_args()
    args.aero_id_args = args.aero_id_args.split()
    args.sim_args = args.sim_args.split()
    winds = [[float(v) for v in w.split(",")] for w in args.winds.split(";") if w.strip()]
    bbstream = find_bbstream(args.bbstream)
    if not os.path.isfile(args.lib):
        sys.exit(f"{args.lib} not found: make TARGET=MOCKUP PROFILE=DarkO_ThrowToHover YES=y")
    with ThreadPoolExecutor(max_workers=args.jobs) as ex:
        results = list(ex.map(lambda w: one(w, args, bbstream), winds))
    oks = [report(r, args.tol) for r in results]
    print(f"\n{sum(oks)} of {len(oks)} winds passed")
    return 0 if all(oks) else 1


if __name__ == "__main__":
    sys.exit(main())
