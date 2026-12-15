"""Fit the tailsitter model (actuation + aero + elevon freestream) from the live blackbox stream.

The model has the structure of tailsitterGlobalPhi.py. The wind (--wind-mode):
  direction  the direction from the onboard estimate (wind_dir), locked when the spin is done
             (default); the coarse grid statistics are then built during the flight, only the speed
             is searched. --max-dir-change DEG adds a local direction search at the fit.
             --wind-dir FROM_DEG gives the direction instead (statistics built from the start).
  global     direction and speed searched on the whole flight, after the data collection
  spin       as global, but the wind from the spin phase only
  --wind N E fixes the wind (no estimation).

On the companion:
  bbstream_cli -d /dev/serial0 -b 2000000 -o /dev/stdout -H params.csv \\
      | python3 -m aero_id --csv - --params params.csv --out fits.jsonl

Replay a log on a PC (needs indiflight_log_tools):
  python -m aero_id --log LOG00001.BFL
"""

import argparse
import json
import os
import resource
import sys
import time

import numpy as np

from . import units as Units
from .model import FitConfig, parse_grid
from .phases import PHASES, PhaseTracker, parse_phase_list
from .pipeline import MODES, Estimator, Pipeline
from . import prime as Prime
from .source import BflSource, CsvSource
from .uplink import Uplink


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m aero_id", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    g = p.add_argument_group("input")
    mut_excl = g.add_mutually_exclusive_group(required=True)
    mut_excl.add_argument("--csv", metavar="PATH", help="bbstream_cli CSV, '-' for stdin")
    mut_excl.add_argument("--log", metavar="BFL", help="Replay a log file (PC, needs indiflight_log_tools)")
    g.add_argument("--log-id", type=int, default=None, metavar="N",
                   help="With --log: only the N-th log of the file (default: all, one after the other, as streamed)")
    g.add_argument("--crop", nargs=2, type=float, metavar=("START", "END"),
                   help="With --log: only the samples from START to END s after the first one (e.g. a log without fc_phase)")
    g.add_argument("--follow", action="store_true", help="--csv is a growing file: keep reading (like tail -f)")
    g.add_argument("--idle-timeout", type=float, default=None, help="With --follow: stop after this many seconds without rows")
    g.add_argument("--post-pause", type=float, default=5., help="--csv: after this many seconds without rows the log "
                   "has ended (disarm): fit on everything incl. after the final fit ('post', never uplinked). 0: off")
    g.add_argument("--params", metavar="CSV", help="Streaming (--csv): the header values of the streamed log, written by bbstream_cli -H "
                     "(acc_1G etc.). Waited for up to 30 s if it does not exist yet. With --log the log's own header is used")
    g.add_argument("--acc-1g", type=float, default=2048, help="acc_1G if there is no header")
    g.add_argument("--high-res", type=int, default=0, help="blackbox_high_resolution if there is no header")
    g.add_argument("--acc-lpf-hz", type=float, default=50., help="acc_lpf_hz (onboard PT2 of accSmooth) if there is no header")
    g.add_argument("--batch", type=int, default=64, help="Rows per processing block")

    g = p.add_argument_group("phases (" + ", ".join(PHASES) + ", or 'all')")
    g.add_argument("--phases", default="launch,probing,recovery,spin,waypoints", help="Phases used by the fit")
    g.add_argument("--warmup", type=float, default=0.5, help="Seconds skipped after the start and after a gap (filter settles)")
    g.add_argument("--min-height", type=float, default=0.3, metavar="M",
                   help="Without a throw: leave out samples less than this above the arming point (on the ground; "
                        "needs pos[2] in the stream). 0: off")

    g = p.add_argument_group("wind")
    g.add_argument("--wind-mode", choices=("direction", "global", "spin"), default="direction",
                   help="direction: the direction from the onboard estimate (wind_dir, locked when valid and the spin "
                        "is done; global search if there is none), only the speed is searched; global: wind direction "
                        "and speed searched on the whole flight at the fit; spin: as global, the wind from the spin "
                        "phase only")
    g.add_argument("--wind", nargs=2, type=float, default=None, metavar=("N", "E"),
                   help="Fix the wind (m/s, the air moves to): no wind estimation (testing; 0 0 indoors)")
    g.add_argument("--wind-dir", type=float, default=None, metavar="FROM_DEG",
                   help="Give the wind direction (deg, where the wind comes FROM, as the onboard wind_dir / 10): "
                        "--wind-mode direction with this direction instead of the onboard estimate")
    g.add_argument("--max-dir-change", type=float, default=0., metavar="DEG",
                   help="direction mode: local search around the locked direction at the fit, at most DEG away "
                        "(0: off). If it moves the direction, the coarse grid is rebuilt from the buffer")
    g.add_argument("--wind-speeds", default="0:8:0.5", help="Wind speed grid (m/s): a:b:step or v1,v2,...")

    g = p.add_argument_group("model")
    g.add_argument("--phi-grid", default="0:0.8:0.2", help="phi grid: a:b:step or v1,v2,... (one value: phi fixed)")
    g.add_argument("--refine", type=int, default=2, help="Levels of exact local grids (from the buffer) around the "
                   "grid estimate, each with a 4 times finer step; 0: parabola on the grid only")
    g.add_argument("--d0", nargs="+", default=["auto"], metavar="D0",
                   help="Elevon zero angles (rad), two values, or 'auto' (from the pitch actuation)")
    g.add_argument("--mass", type=float, default=0.564)
    g.add_argument("--inertia", nargs=3, type=float, default=[5.73e-3, 1.35e-3, 5.43e-3], metavar=("IXX", "IYY", "IZZ"))
    g.add_argument("--filter-hz", type=float, default=10., help="Low-pass of all signals (tailsitterGlobalPhi: 10)")
    g.add_argument("--no-imu-offset", action="store_true", help="Do not fit the IMU offset from the CG")
    g.add_argument("--no-elevon-freestream", action="store_true", help="No Ce_m, Ce_n terms")

    g = p.add_argument_group("primer: samples with known zero wind from another flight (prober + recovery indoors)")
    g.add_argument("--prime", metavar="FILE", action="append", default=[],
                   help="A .BFL (all its logs; needs indiflight_log_tools) or a .npz from --prime-save; repeatable")
    g.add_argument("--prime-phases", default="auto", help="Phases of the primer that are used; auto: probing and "
                   "recovery if it has them, else all its flight samples (a hover flown by hand is all 'launch')")
    g.add_argument("--prime-mode", choices=Prime.PRIME_MODES, default="fix",
                   help="fix: the moment actuation terms (and so d0) from a fit on the primer alone, fixed in the "
                        "flight's fit (which has only the flight's samples); joint: the primer samples go into the "
                        "flight's fit, everything is fitted together")
    g.add_argument("--prime-save", metavar="NPZ", help="Save the primer samples (filtered, labelled) for the companion")

    g = p.add_argument_group("return path to the FC (ext_model_mode 1 or 2 on the FC)")
    g.add_argument("--uplink", metavar="TTY", help="Send the final fit to the FC on this serial device (the blackbox "
                   "UART that bbstream_cli reads; opened write-only, settings untouched)")
    g.add_argument("--uplink-interval-ms", type=float, default=20., help="Pause after each packet")

    g = p.add_argument_group("output")
    g.add_argument("--out", metavar="JSONL", help="Append every fit as a JSON line")
    g.add_argument("--plots", metavar="DIR", help="Save plots of every fit to DIR/<kind>_<time>s_*.png (needs matplotlib; "
                   "the time series, model parts, airspeed and elevons, residuals, cost grid); 'show': interactive "
                   "windows instead (the time axes zoom together; processing waits until they are closed)")
    g.add_argument("--once", action="store_true", help="Exit after the final fit")
    g.add_argument("--quiet", action="store_true")

    args = p.parse_args(argv)

    #%% check options
    try:
        d0 = "auto" if args.d0 == ["auto"] else tuple(float(v) for v in args.d0)
        if d0 != "auto" and len(d0) != 2:
            raise ValueError("--d0 takes two values or 'auto'")
        if args.wind is not None and args.wind_dir is not None:
            raise ValueError("--wind and --wind-dir exclude each other")
        if args.wind_dir is not None and args.wind_mode != "direction":
            raise ValueError("--wind-dir works with --wind-mode direction only")
        if args.max_dir_change and (args.wind_mode != "direction" or args.wind is not None):
            raise ValueError("--max-dir-change works with --wind-mode direction only")
        mode = "fixed" if args.wind is not None else "direction" if args.wind_dir is not None else args.wind_mode
        cfg = FitConfig(phases=parse_phase_list(args.phases), wind_speeds=parse_grid(args.wind_speeds),
                        phi_grid=parse_grid(args.phi_grid), d0=d0, imu_offset=not args.no_imu_offset,
                        elevon_freestream=not args.no_elevon_freestream, mass=args.mass, inertia=tuple(args.inertia))
        prime_phases = None if args.prime_phases == "auto" else parse_phase_list(args.prime_phases)
    except ValueError as e:
        p.error(str(e))

    fallback = dict(acc_1g=args.acc_1g, high_resolution=args.high_res, acc_lpf_hz=args.acc_lpf_hz)

    # cmdline logging and output config
    logger = (lambda *a: None) if args.quiet else (lambda *a: print(*a, file=sys.stderr, flush=True))
    out = open(args.out, "a") if args.out else None
    done = {"final": False}
    pipe_ref = {}  # the pipeline, for the plots of a fit
    prime_info = {}  # the primer, in every JSON line (verification that it was read)

    uplink = None
    if args.uplink:
        try:
            uplink = Uplink(Uplink.open_tty(args.uplink), interval_s=args.uplink_interval_ms * 1e-3, log=logger)
        except OSError as e:
            p.error(f"--uplink {args.uplink}: {e}")

    def on_result(kind, t, res, ms):
        logger(f"\n[{kind}] t = {t:.2f} s, solved in {ms:.1f} ms\n{res.summary()}")
        if cfg.fixed and np.nanmin(res.r2[3:]) < 0.:
            logger("NOTE: a moment R^2 is negative with the primer's fixed terms. Either the primer does not fit "
                   "this flight, or gusts dominate: the controller cancels them, the angular acceleration stays "
                   "small while the model's control moments are large. Compare the plots (--plots) of both")
        fit_id = None
        if uplink is not None and kind in ("final", "end"):  # 'post' (after the final) is only logged
            fit_id = uplink.send(res, final=True)
        line = json.dumps(dict(kind=kind, t=float(t), solve_ms=ms, wall=time.time(), uplink_fit_id=fit_id,
                               **res.to_dict(), primer=prime_info or None))
        if out:
            out.write(line + "\n")
            out.flush()
        else:
            print(line, flush=True)
        if args.plots:
            try:
                from . import plots
                paths = plots.save(pipe_ref["pipe"].est, res, None if args.plots == "show" else args.plots,
                                   kind=f"{kind}_{t:.0f}s")
                if paths:
                    logger(f"plots: {', '.join(paths)}")
            except ImportError as e:
                logger(f"WARNING: no plots ({e})")
        if kind in ("final", "end"):
            done["final"] = True

    #%% pipeline factory (the units are given when it is called)
    tracker = PhaseTracker(min_height=args.min_height)

    def make(units):
        est = Estimator(cfg, mode=mode, wind=args.wind, refine=args.refine, log=logger,
                        wind_from_deg=args.wind_dir, max_dir_change=args.max_dir_change or None)
        if prime_lab is not None and args.prime_mode == "joint":
            est.set_prime(prime_lab, prime_sig)
        pipe_ref["pipe"] = Pipeline(est, units, filter_hz=args.filter_hz, warmup_s=args.warmup,
                                    tracker=tracker, on_result=on_result, uplink=uplink, log=logger)
        return pipe_ref["pipe"]

    #%% primer
    prime_lab = prime_sig = None
    if args.prime:
        mk = lambda est, units, tr: Pipeline(est, units, filter_hz=args.filter_hz, warmup_s=args.warmup, tracker=tr,
                                             on_result=lambda *a: None, uplink=None, log=lambda *a: None)
        parts = []
        for path in args.prime:
            try:
                parts.append(Prime.load_prime(path, None if prime_phases is None else sorted(prime_phases, key=PHASES.index), mk, Units.Units(),
                                              lambda prm: Units.Units.from_header(prm, **fallback), log=logger,
                                              batch=args.batch, min_height=args.min_height))
            except (OSError, ValueError, ImportError) as e:
                p.error(f"--prime {path}: {e}")
        parts = [(l, s) for l, s in parts if len(l)]
        if not parts:
            p.error("--prime: no samples in the primer phases " + args.prime_phases)
        prime_lab = np.concatenate([l for l, _ in parts])
        prime_info.update(files=list(args.prime), mode=args.prime_mode, samples=int(len(prime_lab)),
                          per_phase={PHASES[k]: int(np.sum(prime_lab == k)) for k in np.unique(prime_lab)})
        prime_sig = {k: np.concatenate([s[k] for _, s in parts]) for k in parts[0][1]}
        if args.prime_mode == "joint":  # the primer's samples are always fitted
            cfg.phases = set(cfg.phases) | {PHASES[k] for k in np.unique(prime_lab)}
        if args.prime_save:
            Prime.save_prime(args.prime_save, prime_lab, prime_sig)
            logger(f"primer saved to {args.prime_save}")
        if args.prime_mode == "fix":
            pres = Prime.fit_prime(cfg, prime_lab, prime_sig, refine=args.refine)
            if pres is None:
                p.error("--prime: too few primer samples to fit")
            cfg.fixed = Prime.moment_actuation(pres)
            logger(f"\n[primer] fit on the primer alone (no wind), its {len(cfg.fixed)} moment actuation terms are "
                   f"fixed in the flight's fit:\n{pres.summary()}")
            ok = Prime.check_prime(pres, log=logger)
            th = dict(zip(pres.act_names, pres.theta_act))
            prime_info.update(fixed=len(cfg.fixed), key_terms_ok=bool(ok), d0=pres.d0,
                              key_terms={k: float(th[k]) for k in Prime.KEY_TERMS})
        # a 'primer' line at once, before the flight: on the companion, check it in the --out file before takeoff
        line = json.dumps(dict(kind="primer", wall=time.time(), primer=prime_info,
                               fit=pres.to_dict() if args.prime_mode == "fix" else None))
        if out:
            out.write(line + "\n")
            out.flush()
        else:
            print(line, flush=True)
        logger(f"primer: {prime_info['samples']} samples from {len(args.prime)} file(s), mode {args.prime_mode}"
               + (f", {prime_info['fixed']} terms fixed" if args.prime_mode == "fix" else "")
               + f" (line 'kind': 'primer' in {args.out or 'stdout'})")

    #%% understand header and units
    t0 = time.perf_counter()
    if args.log:
        source = BflSource(args.log, make(Units.Units()).names, batch=args.batch, crop=args.crop, log_id=args.log_id)
        if source.n_logs > 1:
            logger(f"{args.log}: {source.n_logs} logs, replayed one after the other")
        units = Units.Units.from_header(source.params, **fallback)
    else:
        params = {}
        if args.params:
            for _ in range(300):
                if os.path.exists(args.params):
                    try:
                        params = Units.read_params_csv(args.params)
                    except (OSError, ValueError):
                        params = {}
                    if "acc_1G" in params:
                        break
                time.sleep(0.1)
            if not params:
                logger(f"WARNING: no header values in {args.params}, using --acc-1g/--high-res")
        units = Units.Units.from_header(params, **fallback)
        source = CsvSource(args.csv, make(units).names, batch=args.batch, follow=args.follow,
                           idle_timeout_s=args.idle_timeout, pause_s=args.post_pause or None)
    logger(f"units: {units.describe()}")

    #%% make pipeline and feed it blocks
    pipe = make(units)
    t_read = time.perf_counter()
    try:
        for block in source:
            if len(block) == 0:
                pipe.pause()
                continue
            pipe.feed(block)
            if args.once and done["final"]:
                break
        else:
            pipe.end()
    except KeyboardInterrupt:
        pipe.end(reason="interrupted")
    t1 = time.perf_counter()
    rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.
    logger(f"\n{pipe.rows} rows ({pipe.rows / max(pipe.fs or 1, 1):.0f} s of flight) in {t1 - t_read:.1f} s processing "
        f"(+{t_read - t0:.1f} s loading), max RSS {rss:.0f} MB; samples per phase: "
        + ", ".join(f"{k} {v}" for k, v in zip(PHASES, pipe.est.count)))
    if uplink is not None:
        uplink.close(wait_s=0. if args.log else 5.)
        logger("uplink: " + (", ".join(f"fit {i} {o}" for i, o in uplink.history) or "nothing acked"))
    if out:
        out.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
