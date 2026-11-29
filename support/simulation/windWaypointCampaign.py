# Runs windSpinTailsitterSim.py (throw, wind learning by spinning, then the waypoint
# plan of flight/pos_ctl.c) for several winds and learner modes, in parallel, and
# prints a comparison table.
#
# Modes (all with --throw):
#   learn_off      no learner, position profile 0
#   learn_fx3      learner on, learner_mode_fx = 3 (learn in flight and while probing)
#   learn_timeout  learner on, learner_mode_fx = 6 (learn while probing and for
#                  learner_flight_timeout_ms after the probing ended)
# For the first wind, every mode is also flown with position_waypoints_into_wind = 0.
#
# Every run happens in its own directory below --out (eeprom.bin, logs-mockup/, the
# console output and summary.json of the run), so runs can go in parallel. The blackbox
# log of each run is also copied to <out>/<run name>.BFL.
#
# More commands to reproduce the experiments: windWaypointCampaign.md
#
# Example (after `make TARGET=MOCKUP PROFILE=DarkO_ThrowToHover YES=y`):
#   python support/simulation/windWaypointCampaign.py --jobs 4
#   python support/simulation/windWaypointCampaign.py --modes learn_off --winds 0,3,0 --waypoint-time 60
#
# Needs indiflight_log_tools with the wind_* decoding (support/LogAnalysis/indiflight_log_tools)
# for the analysis. Put it on PYTHONPATH if the installed one is older.
#
# Copyright 2026 Till Blaha (Delft University of Technology)
#
# This program is free software: you can redistribute it and/or modify it
# under the terms of the GNU General Public License as published by the Free
# Software Foundation, either version 3 of the License, or (at your option)
# any later version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
# FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
# more details.
#
# You should have received a copy of the GNU General Public License along
# with this program. If not, see <https://www.gnu.org/licenses/>.

import argparse
import csv
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))

MODES = {
    "learn_off": [],
    "learn_fx3": ["--learn", "--set", "learner_mode_fx=3"],
    "learn_timeout": ["--learn", "--set", "learner_mode_fx=6"],
}


def wind_name(wind):
    return "w" + "_".join(f"{v:g}".replace("-", "m").replace(".", "p") for v in wind)


def build_runs(args):
    runs = []
    for vname, vsets in args.variants:
          for mode in args.modes:
            for i, wind in enumerate(args.winds):
                variants = [("", [])]
                if i == 0 and not args.no_off_variant:
                    variants.append(("_headwind_off", []))
                for suffix, extra in variants:
                    extra = list(extra) + [a for s in vsets for a in ("--set", s)]
                    if mode == "learn_timeout":
                        extra += ["--set", f"learner_flight_timeout_ms={args.timeout_ms}"]
                    runs.append({
                        "name": f"{vname + '_' if vname else ''}{mode}_{wind_name(wind)}{suffix}",
                        "mode": mode,
                        "wind": wind,
                        "into_wind": suffix == "",
                        "args": MODES[mode] + extra,
                    })
    return runs


def run_one(run, args, out_dir):
    wd = os.path.join(out_dir, run["name"])
    os.makedirs(wd, exist_ok=True)
    profile = os.path.abspath(args.profile)
    if not run["into_wind"]:
        # a copy with the setting off in all position profiles (the learned one is not the one in use before learning)
        profile = os.path.join(wd, "profile_headwind_off.txt")
        with open(args.profile) as f:
            text = re.sub(r"^set position_waypoints_into_wind\s*=\s*\d+", "set position_waypoints_into_wind = 0", f.read(), flags=re.M)
        with open(profile, "w") as f:
            f.write(text)
    cmd = [sys.executable, os.path.join(HERE, "windSpinTailsitterSim.py"),
           "--sil", os.path.abspath(args.lib),
           "--sil-profile-txt", profile,
           "--throw", "--no-vis", "--no-real-time", "--analyse", "--waypoints",
           "--wind", *[str(v) for v in run["wind"]],
           "--waypoint-time", str(args.waypoint_time),
           "--summary-json", os.path.join(wd, "summary.json"),
           *[a for s in args.set for a in ("--set", s)],
           *run["args"]]
    t0 = time.time()
    with open(os.path.join(wd, "console.txt"), "w") as log:
        log.write(" ".join(cmd) + "\n")
        log.flush()
        proc = subprocess.run(cmd, cwd=wd, stdout=log, stderr=subprocess.STDOUT,
                              env={**os.environ, "PYTHONUNBUFFERED": "1"})
    result = dict(run, returncode=proc.returncode, wall_s=round(time.time() - t0, 1))
    logs = sorted(glob.glob(os.path.join(wd, "logs-mockup", "LOG*.BFL")))
    if logs:
        shutil.copy(logs[-1], os.path.join(out_dir, run["name"] + ".BFL")) # all logs in one place
        result["log"] = run["name"] + ".BFL"
    try:
        with open(os.path.join(wd, "summary.json")) as f:
            result.update(json.load(f))
    except (OSError, ValueError):
        pass
    return result


def fmt(v, spec=".1f"):
    return "-" if v is None else format(v, spec)


def table(results):
    cols = ["name", "wind est err [deg]", "crashed", "plan finished", "plan time [s]", "switches (15)",
            "headwind <20deg [%]", "final dist [m]", "height err rms [m]", "min height [m]"]
    rows = []
    for r in results:
        if "crashed" not in r:
            rows.append([r["name"], "-", f"FAILED (rc {r['returncode']}, see console.txt)"] + ["-"] * 7)
            continue
        rows.append([r["name"], fmt(r.get("wind_est_error_deg")), str(r["crashed"]), str(r["plan_finished"]),
                     fmt(r.get("plan_time_s")), fmt(r.get("waypoint_switches"), "d"),
                     fmt(r.get("headwind_within_20deg_pct"), ".0f"), fmt(r.get("final_dist_m"), ".2f"),
                     fmt(r.get("height_err_rms_m"), ".2f"), fmt(r.get("min_height_m"), ".2f")])
    # the failed rows have one cell less than cols; pad
    rows = [row + ["-"] * (len(cols) - len(row)) for row in rows]
    widths = [max(len(c), *(len(row[i]) for row in rows)) for i, c in enumerate(cols)]
    line = lambda cells: "| " + " | ".join(c.ljust(w) for c, w in zip(cells, widths)) + " |"
    out = [line(cols), "|" + "|".join("-" * (w + 2) for w in widths) + "|"]
    out += [line(row) for row in rows]
    return "\n".join(out), cols, rows


if __name__ == "__main__":
    p = argparse.ArgumentParser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    p.add_argument("--lib", default=os.path.join(REPO, "obj/main/indiflight_MOCKUP.so"), help="SIL library")
    p.add_argument("--profile", default=os.path.join(REPO, "configs/profiles/DarkO_ThrowToHover.txt"), help="Profile for the SIL")
    p.add_argument("--out", default=None, help="Output directory. Default: logs-campaign/<timestamp> below the current directory")
    p.add_argument("--jobs", type=int, default=4, help="Simulations in parallel")
    p.add_argument("--modes", nargs="+", choices=list(MODES), default=list(MODES), help="Learner modes to run")
    p.add_argument("--winds", nargs="+", default=["0,3,0", "3,0,0", "0,5,0", "0,0,0"], metavar="N,E,D",
                   help="Wind velocities in NED, m/s (where the air moves TO)")
    p.add_argument("--waypoint-time", type=float, default=180., help="Longest time in seconds to fly the waypoint plan")
    p.add_argument("--timeout-ms", type=int, default=1000, help="learner_flight_timeout_ms for learn_timeout")
    p.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="CLI setting for all runs, after the profile, e.g. learner_position_i_ratio=25. Can be repeated")
    p.add_argument("--variant", action="append", default=[], metavar="NAME=SET;SET;..", help="Run everything once more per variant, with these settings (separated by ;, see --set). Without any: one run without extra settings. Can be repeated")
    p.add_argument("--no-off-variant", action="store_true", help="Skip the position_waypoints_into_wind = 0 run for the first wind")
    p.add_argument("--dry-run", action="store_true", help="Only list the runs")
    args = p.parse_args()

    args.variants = []
    for v in args.variant:
        vname, _, vsets = v.partition("=")
        args.variants.append((vname, [x for x in vsets.split(";") if x]))
    args.variants = args.variants or [("", [])]
    args.winds = [[float(v) for v in w.split(",")] for w in args.winds]
    if any(len(w) != 3 for w in args.winds):
        p.error("--winds needs N,E,D triples")
    if not os.path.isfile(args.lib):
        p.error(f"{args.lib} not found. Build it: make TARGET=MOCKUP PROFILE=DarkO_ThrowToHover YES=y")

    runs = build_runs(args)
    if args.dry_run:
        for r in runs:
            print(r["name"], " ".join(r["args"]))
        sys.exit(0)

    out_dir = os.path.abspath(args.out or os.path.join("logs-campaign", time.strftime("%Y%m%d-%H%M%S")))
    os.makedirs(out_dir, exist_ok=True)
    print(f"{len(runs)} runs, {args.jobs} in parallel, output in {out_dir}")

    results = []
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures = {pool.submit(run_one, r, args, out_dir): r for r in runs}
        for fut in as_completed(futures):
            res = fut.result()
            results.append(res)
            print(f"  [{len(results)}/{len(runs)}] {res['name']}: rc {res['returncode']}, {res['wall_s']} s")

    order = {r["name"]: i for i, r in enumerate(runs)}
    results.sort(key=lambda r: order[r["name"]])
    text, cols, rows = table(results)
    print("\n" + text)
    with open(os.path.join(out_dir, "results.md"), "w") as f:
        f.write(text + "\n")
    with open(os.path.join(out_dir, "results.json"), "w") as f:
        json.dump(results, f, indent=1)
    with open(os.path.join(out_dir, "results.csv"), "w", newline="") as f:
        csv.writer(f).writerows([cols] + rows)
    print(f"\nwritten: {out_dir}/results.md, results.json, results.csv")
