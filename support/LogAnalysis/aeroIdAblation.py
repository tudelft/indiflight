"""Table of the aero_id wind modes on the SIL flight scenarios (ablation).

Reads <root>/<scenario>/<wind>/fits_<mode>.jsonl, written by
  support/companion/aero_id/sim_aero_id.py --tag <mode> --out <root>/<scenario> ...
and compares the final fit with the simulated craft (sim_aero_id.TRUE_*). The lift direction psi and
Phi_rot[0,0] are from tailsitterGlobalPhi.py's eigenvector analysis (aeroModelComparison.lift_direction).

  python aeroIdAblation.py ../../obj/aero_id_ablation [--modes direction global spin fixed] [--suffix _c]

Write-up, commands and results: aeroIdAblation.md.
"""

import argparse
import glob
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "companion", "aero_id"))
from sim_aero_id import TRUE_D0, TRUE_PHI, TRUE_PHI_MATRIX  # noqa: E402
from aeroModelComparison import lift_direction  # noqa: E402

MODES = ["direction", "global", "spin", "fixed"]


def true_wind(run_dir):
    con = open(os.path.join(run_dir, "console.txt")).readline().split()
    i = con.index("--wind")
    return np.array([float(v) for v in con[i + 1:i + 4]])


def angle(a, b):
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1., 1.))))


def row(scenario, run_dir, mode, suffix=""):
    path = os.path.join(run_dir, f"fits_{mode}{suffix}.jsonl")
    if not os.path.exists(path):
        return None
    recs = [json.loads(line) for line in open(path)]
    f = [r for r in recs if r["kind"] in ("final", "end")][-1]
    w = true_wind(run_dir)
    V = float(np.linalg.norm(w))
    tdir = w / V if V > 0 else None
    dir_err = angle(f["wind_dir"], tdir) if f["wind_dir"] and tdir is not None else np.nan
    ws = f.get("wind_source") or ""
    src = ("given" if "fixed" in ws or "--wind-dir" in ws else
           "lock + local" if "local search" in ws else
           "lock" if "onboard estimate" in ws else
           "none" if "too little wind" in ws else
           "search" if "search" in ws else "?")
    Phi = np.array(f["Phi"], dtype=float)
    L = lift_direction(Phi)
    rel = lambda v, t: 100. * (v / t - 1.)
    return dict(scenario=scenario, wind=f"{w[0]:g},{w[1]:g}", mode=mode, kind=f["kind"], dir_err=dir_err, src=src,
                speed=f["wind_speed"], true_speed=V, phi=f["phi"], d0=f["d0"],
                cxu=rel(Phi[0, 0], TRUE_PHI_MATRIX[0, 0]), czu=rel(Phi[0, 2], TRUE_PHI_MATRIX[0, 2]),
                cmq=rel(Phi[4, 4], TRUE_PHI_MATRIX[4, 4]), cnr=rel(Phi[5, 5], TRUE_PHI_MATRIX[5, 5]),
                psi=L["psi_deg"], rot00=rel(L["Phi_rot"][0, 0], TRUE_PHI_MATRIX[0, 0]),
                d0_err=float(np.max(np.abs(np.array(f["d0"]) - TRUE_D0))), solve_s=f["solve_ms"] / 1e3,
                n=f["samples"]["used"])


def fmt(v, f):
    return "–" if v is None or (isinstance(v, float) and not np.isfinite(v)) else format(v, f)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("root")
    p.add_argument("--json", help="Write the rows as JSON")
    p.add_argument("--modes", nargs="+", default=MODES, help="Modes (fits_MODE.jsonl)")
    p.add_argument("--suffix", default="", help="Read fits_MODE<SUFFIX>.jsonl")
    args = p.parse_args()
    rows = []
    for sdir in sorted(glob.glob(os.path.join(args.root, "*/"))):
        for wdir in sorted(glob.glob(os.path.join(sdir, "w*/"))):
            for m in args.modes:
                r = row(os.path.basename(sdir.rstrip("/")), wdir, m, args.suffix)
                if r:
                    rows.append(r)
    print(f"truth: phi {TRUE_PHI:.3f}, d0 {TRUE_D0}, lift direction 0 deg, Phi[0,0] {TRUE_PHI_MATRIX[0, 0]:.4f}\n")
    print("| scenario | wind (N,E) | mode | wind from | dir. err | speed (true) | phi | d0 err | Cxu | Czu | Cmq | Cnr "
          "| psi lift | Phi_rot[0,0] | solve s |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        print(f"| {r['scenario']} | {r['wind']} | {r['mode']} | {r['src']} | {fmt(r['dir_err'], '.1f')}° "
              f"| {fmt(r['speed'], '.2f')} ({r['true_speed']:.2f}) | {r['phi']:.3f} | {r['d0_err']:.3f} "
              f"| {r['cxu']:+.1f} % | {r['czu']:+.1f} % | {r['cmq']:+.1f} % | {r['cnr']:+.1f} % "
              f"| {r['psi']:+.2f}° | {r['rot00']:+.2f} % | {r['solve_s']:.2f} |")
    if args.json:
        with open(args.json, "w") as fh:
            json.dump(rows, fh, indent=1)


if __name__ == "__main__":
    main()
