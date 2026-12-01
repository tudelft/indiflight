"""Compare the Phi aero models of tailsitterGlobalPhi, tailsitterFFAero (global-phi) and aero_id on SIL logs.

For every model, the direction of most-efficient lift is found with the eigenvector analysis of
tailsitterGlobalPhi.py (the "rotate about z so that Phi_vv[0,1] vanishes" cell): the eigenvectors of
the symmetric 2x2 xy block Phi[:2, :2] are its principal axes, psi is the angle of the axis with
the larger eigenvalue, and Phi_rot = R6^T Phi R6 is Phi in the rotated frame. Phi_rot[0,0] is
then the lift coefficient along that direction.

Models:
  globalphi   tailsitter_id.global_phi.fit_global_phi on the no-wind log (= tailsitterGlobalPhi.py
              with ROTATE_XY_TARGETS off; same model, preprocessing, exclusions and 100 LBFGS epochs)
  ffaero      tailsitterFFAero.py with the global-phi actuation source fitted on the same log: aero
              part of GlobalPhi stripped, aero_fit.fit_aero_outer on the residual, wind fixed to 0,
              phi fitted (--fit-phi). Same calls as the CLI (see tailsitterFFAero.py).
  aero_id     final fit in <run dir>/fits.jsonl of support/companion/aero_id/sim_aero_id.py
  truth       the TailsitterPhi of support/simulation/windSpinTailsitterSim.py

GlobalPhi and FFAero use the span from 0.5 s after the throw (fc_phase: armed, throw state THROWN,
not holding idle, motors on) to the end of WAYPOINT_MODE, i.e. what aero_id uses (launch, probing,
recovery, spin, waypoints; it also skips 0.5 s warmup).

  python aeroModelComparison.py --nowind-dir ../../obj/aero_model_comparison/w0_0_0 \\
      --aero-id-dirs ../../obj/aero_model_comparison/w0_0_0 ../../obj/aero_model_comparison/w0_3_0 \\
                     ../../obj/aero_model_comparison/wm2_m2_0 \\
      --json ../../obj/aero_model_comparison/comparison.json
"""

import argparse
import glob
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "companion", "aero_id"))
from sim_aero_id import TRUE_PHI, TRUE_PHI_MATRIX  # noqa: E402  (the simulated craft)

# Phi entries (lower triangle, as tailsitter_id.global_phi.PHI_INDEX) and display names
PHI_ENTRIES = {
    "Cxu": (0, 0), "Cyu": (1, 0), "Cyv": (1, 1), "Czu": (2, 0), "Czv": (2, 1), "Czw": (2, 2),
    "Clv": (3, 1), "Clp": (3, 3), "Cmu": (4, 0), "Cmw": (4, 2), "Cmq": (4, 4),
    "Cnv": (5, 1), "Cnp": (5, 3), "Cnr": (5, 5),
}


def lift_direction(PHI):
    """tailsitterGlobalPhi.py, 'rotate about z so that the xy coupling Phi_vv[0,1] vanishes' (verbatim)."""
    lam, V = np.linalg.eigh(PHI[:2, :2])
    V = V[:, ::-1]                      # order by descending eigenvalue, x-like axis first
    if V[0, 0] < 0: V[:, 0] *= -1       # make the first axis point along +x-ish ...
    V[:, 1] = np.array([-V[1, 0], V[0, 0]])  # ... and the second 90 deg ccw, so det(R) = +1
    psi = np.arctan2(V[1, 0], V[0, 0])  # rotation angle of the new axes w.r.t. the old ones (about z)

    Rz = np.eye(3)
    Rz[:2, :2] = V
    R6 = np.kron(np.eye(2), Rz)         # velocities and body rates rotate identically
    PHI_rot = R6.T @ PHI @ R6           # coefficients expressed in the rotated frame
    return dict(psi_deg=float(np.degrees(psi)), eig_xy=lam[::-1].tolist(), Phi_rot=PHI_rot)


def flight_span(data, warmup=0.5):
    p = data['fc_phase'].to_numpy().astype(int)
    t = data['timeS'].to_numpy()
    flying = (((p & 7) >= 4 + 1) & ((p >> 9) & 1 == 1) & ((p >> 13) & 1 == 0)
              & (data[['motor[0]', 'motor[1]']].to_numpy() > 0).any(axis=1))
    wp = (p >> 11) & 1 == 1
    return float(t[flying][0] + warmup), float(t[wp][-1])


def fit_globalphi_and_ffaero(logfile, fixed_phi=None):
    from tailsitter_id.data import load_log, prepare_flight_data
    from tailsitter_id import global_phi, aero_fit

    log, _ = load_log(logfile, reset_time=True)
    span = flight_span(log.data)
    print(f"crop {span[0]:.3f} s to {span[1]:.3f} s")

    # GlobalPhi: tailsitterFFAero.py global-phi --source-crop span (identical to tailsitterGlobalPhi.py without rotation)
    _, src = load_log(logfile, reset_time=True, crop=span)
    t0 = time.perf_counter()
    act, model, _ = global_phi.fit_global_phi(src, name="global phi", epochs=100, use_acc_smooth=True, verbose=False,
                                              fixed_phi=fixed_phi)
    t_gp = time.perf_counter() - t0
    print(f"GlobalPhi fit (preprocessing + 100 LBFGS epochs): {t_gp:.1f} s")
    gp = dict(Phi=global_phi.phi_matrix(model), phi=model.sqrtphi.item() ** 2, d0=act.d0.tolist(),
              wind=[0., 0.], extra=dict(fit_s=t_gp))
    print("\nGlobalPhi:")
    global_phi.print_parameters(act.parameters)

    # FFAero, target = same log and span, defaults (5 Hz causal, vel, accADCafterRpm), --fit-phi, wind 0
    _, data = load_log(logfile, reset_time=True, crop=span)
    fd = prepare_flight_data(data, name="ffaero", filter_hz=5., zero_phase=False,
                             vel_source="vel", acc_source="accADCafterRpm")
    t0 = time.perf_counter()
    res = aero_fit.fit_aero_outer(fd, act.predict(fd), act.m, act.I, act.d0, wind0=[0., 0.],
                                  phi0=0. if fixed_phi is None else fixed_phi,
                                  fit_wind=False, fit_phi=fixed_phi is None)
    t_ff = time.perf_counter() - t0
    print(f"FFAero aero fit (actuation prediction + aero fit): {t_ff:.1f} s")
    print("\nFFAero:")
    aero_fit.print_result(res)
    ff = dict(Phi=res.Phi, phi=float(res.phi), d0=res.d0.tolist(), wind=res.wind[:2].tolist(),
              extra=dict(Ce_m=float(res.theta[aero_fit.N_PHI]), Ce_n=float(res.theta[aero_fit.N_PHI + 1]),
                         r2=res.r2.tolist(), fit_s=t_ff))
    return span, gp, ff


def load_aero_id(run_dir, fits="fits.jsonl"):
    recs = [json.loads(line) for line in open(os.path.join(run_dir, fits))]
    f = [r for r in recs if r["kind"] in ("final", "end")][-1]
    return dict(Phi=np.array(f["Phi"], dtype=float), phi=f["phi"], d0=f["d0"],
                wind=None if f["wind"] is None else f["wind"][:2],
                extra=dict(wind_speed=f["wind_speed"], wind_dir=f["wind_dir"], wind_source=f["wind_source"],
                           Ce_m=f["aero"]["Ce_m"], Ce_n=f["aero"]["Ce_n"], r2=f["r2"], samples=f["samples"]))


def true_wind(run_dir):
    con = open(os.path.join(run_dir, "console.txt")).readline().split()
    i = con.index("--wind")
    return [float(v) for v in con[i + 1:i + 4]]


def fit_globalphi_script(logfile, crop):
    """tailsitterGlobalPhi.py as it is (ROTATE_XY_TARGETS off): IndiflightLog(timeRange), accSmooth, 100 epochs."""
    from indiflight_log_tools import IndiflightLog
    from tailsitter_id import global_phi
    log = IndiflightLog(logfile, resetTime=True, timeRange=(crop[0] * 1000, crop[1] * 1000))
    prep = global_phi.prepare_data(log.data, use_acc_smooth=True, servo1_sign=1, xy_rotation=None)
    model = global_phi.fit(prep['x'], prep['y_true'], prep['n_samples'], exclude=['czd2', 'cndd', 'cmww'],
                           epochs=100, lr=5e-1, verbose=False)
    return dict(Phi=global_phi.phi_matrix(model), phi=model.sqrtphi.item() ** 2,
                d0=model.d0.detach().numpy().ravel().tolist(), wind=[0., 0.], extra={})


def load_aero_id_file(path):
    return load_aero_id(os.path.dirname(path) or ".", os.path.basename(path))


def table(models):
    names = list(models)
    out = ["| | " + " | ".join(names) + " |", "|---|" + "---|" * len(names)]

    def row(label, fn):
        out.append(f"| {label} | " + " | ".join(fn(m) for m in models.values()) + " |")

    row("wind used (N, E)", lambda m: "–" if m is models.get("truth") else "0 (ground speed)" if m["wind"] is None
        else f"{m['wind'][0]:+.2f}, {m['wind'][1]:+.2f}")
    row("phi", lambda m: f"{m['phi']:.3f}")
    row("d0", lambda m: f"{m['d0'][0]:+.3f}, {m['d0'][1]:+.3f}")
    for n, (i, j) in PHI_ENTRIES.items():
        t = TRUE_PHI_MATRIX[i, j]

        def cell(m, i=i, j=j, t=t):
            v = m["Phi"][i, j]
            return f"{v:+.4e}" + (f" ({100 * (v / t - 1):+.1f} %)" if t != 0 and "truth" in models
                                  and m is not models["truth"] else "")
        row(f"{n} Phi[{i},{j}]", cell)
    row("**psi lift (deg)**", lambda m: f"**{m['lift']['psi_deg']:+.2f}**")
    row("eig Phi[:2,:2]", lambda m: ", ".join(f"{v:.4e}" for v in m["lift"]["eig_xy"]))
    t00 = TRUE_PHI_MATRIX[0, 0]
    row("**Phi_rot[0,0]**", lambda m: f"**{m['lift']['Phi_rot'][0, 0]:+.4e}**"
        + (f" ({100 * (m['lift']['Phi_rot'][0, 0] / t00 - 1):+.2f} %)" if "truth" in models
           and m is not models["truth"] else ""))
    row("Phi_rot[0,1] (should be 0)", lambda m: f"{m['lift']['Phi_rot'][0, 1]:+.1e}")
    return "\n".join(out)


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--nowind-dir", help="sim_aero_id run dir of the no-wind flight (GlobalPhi, FFAero)")
    p.add_argument("--aero-id-dirs", nargs="+", default=[], help="sim_aero_id run dirs (aero_id fits)")
    p.add_argument("--real-log", help="Instead of the SIL: a real log, GlobalPhi as tailsitterGlobalPhi.py runs it, "
                   "against the aero_id fits of --real-aero-id (no truth)")
    p.add_argument("--real-crop", nargs=2, type=float, default=[20., 90.], help="GlobalPhi's timeRange (s) on --real-log")
    p.add_argument("--real-aero-id", nargs="+", default=[], metavar="LABEL=JSONL", help="aero_id fit files for --real-log")
    p.add_argument("--fits", default="fits.jsonl", help="aero_id fit file name in the run dirs")
    p.add_argument("--json", help="Write all models and results as JSON")
    p.add_argument("--fixed-phi", type=float, help="Hold phi at this value in GlobalPhi and FFAero instead of fitting it "
                   "(for aero_id use its --phi-grid with one value, and --fits for that run)")
    args = p.parse_args()

    if args.real_log:
        models = {f"GlobalPhi script ({args.real_crop[0]:g}-{args.real_crop[1]:g} s)": fit_globalphi_script(args.real_log, args.real_crop)}
        for item in args.real_aero_id:
            label, path = item.split("=", 1)
            models[label] = load_aero_id_file(path)
        for m in models.values():
            m["lift"] = lift_direction(m["Phi"])
        print("\n" + table(models))
        if args.json:
            enc = lambda o: o.tolist() if isinstance(o, np.ndarray) else str(o)
            with open(args.json, "w") as f:
                json.dump(dict(log=args.real_log, models=models), f, indent=1, default=enc)
        return
    if not args.nowind_dir:
        p.error("--nowind-dir or --real-log is required")
    log = sorted(glob.glob(os.path.join(args.nowind_dir, "logs-mockup", "*.BFL")))[-1]
    span, gp, ff = fit_globalphi_and_ffaero(log, args.fixed_phi)
    models = {"truth": dict(Phi=TRUE_PHI_MATRIX.copy(), phi=TRUE_PHI, d0=[-0.3618, -0.154], wind=None, extra={}),
              "GlobalPhi (0 wind)": gp, "FFAero/global-phi (0 wind)": ff}
    for d in args.aero_id_dirs:
        w = true_wind(d)
        models[f"aero_id, wind {w[0]:g},{w[1]:g} m/s"] = load_aero_id(d, args.fits)
    for m in models.values():
        m["lift"] = lift_direction(m["Phi"])

    print("\n" + table(models))
    if args.json:
        enc = lambda o: o.tolist() if isinstance(o, np.ndarray) else str(o)
        with open(args.json, "w") as f:
            json.dump(dict(log=log, span=span, models=models), f, indent=1, default=enc)


if __name__ == "__main__":
    main()
