"""Fit the tailsitter model (actuation + aero + elevon freestream) from the live blackbox stream.

The model has the structure of tailsitterGlobalPhi.py. The wind speed is estimated along the wind
direction from the onboard estimator (or --wind-dir), and the direction is refined around it.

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

from . import units as Units
from .model import FitConfig, parse_grid
from .phases import PHASES, PhaseTracker, parse_phase_list
from .pipeline import Estimator, Pipeline
from .source import BflSource, CsvSource
from .uplink import Uplink


def main(argv=None):
    p = argparse.ArgumentParser(prog="python -m aero_id", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    g = p.add_argument_group("input")
    mut_excl = g.add_mutually_exclusive_group(required=True)
    mut_excl.add_argument("--csv", metavar="PATH", help="bbstream_cli CSV, '-' for stdin")
    mut_excl.add_argument("--log", metavar="BFL", help="Replay a log file (PC, needs indiflight_log_tools)")
    g.add_argument("--follow", action="store_true", help="--csv is a growing file: keep reading (like tail -f)")
    g.add_argument("--idle-timeout", type=float, default=None, help="With --follow: stop after this many seconds without rows")
    g.add_argument("--params", metavar="CSV", help="Streaming (--csv): the header values of the streamed log, written by bbstream_cli -H "
                     "(acc_1G etc.). Waited for up to 30 s if it does not exist yet. With --log the log's own header is used")
    g.add_argument("--acc-1g", type=float, default=2048, help="acc_1G if there is no header")
    g.add_argument("--high-res", type=int, default=0, help="blackbox_high_resolution if there is no header")
    g.add_argument("--batch", type=int, default=64, help="Rows per processing block")

    g = p.add_argument_group("phases (" + ", ".join(PHASES) + ", or 'all')")
    g.add_argument("--phases", default="launch,probing,recovery,spin,waypoints", help="Phases used by the fit")
    g.add_argument("--hover-speed", type=float, default=0.5, help="Trigger: speed below (m/s) after WAYPOINT_MODE ended")
    g.add_argument("--hover-rate", type=float, default=0.5, help="Trigger: body rate below (rad/s)")
    g.add_argument("--hover-time", type=float, default=1.0, help="Trigger: for this long (s)")
    g.add_argument("--update-every", type=float, default=None, metavar="S", help="Also fit every S seconds during the waypoints")
    g.add_argument("--warmup", type=float, default=0.5, help="Seconds skipped after the start and after a gap (filter settles)")

    g = p.add_argument_group("wind")
    g.add_argument("--wind-dir", nargs="+", default=["log"], metavar="DIR",
                   help="Start of the direction search: 'log' (the onboard wind estimator in the stream) or N E D, "
                        "the direction the air moves to")
    g.add_argument("--wind-speed", type=float, default=None, metavar="V",
                   help="Fix the wind speed (m/s) along the start direction: overrides all wind estimation (testing)")
    g.add_argument("--no-dir-search", action="store_true", help="Use the start direction as it is")
    g.add_argument("--max-dir-change", type=float, default=20., metavar="DEG",
                   help="Largest change of the direction search from the start")
    g.add_argument("--wind-speeds", default="0:8:0.5", help="Wind speed grid (m/s): a:b:step or v1,v2,...")

    g = p.add_argument_group("model")
    g.add_argument("--phi-grid", default="0:0.8:0.2", help="phi grid: a:b:step or v1,v2,... (one value: phi fixed)")
    g.add_argument("--refine", type=int, default=2, help="Levels of exact local grids (from the buffer) around the "
                   "grid estimate, each with a 4 times finer step; 0: interpolate the grid only")
    g.add_argument("--d0", nargs="+", default=["auto"], metavar="D0",
                   help="Elevon zero angles (rad), two values, or 'auto' (from the pitch actuation)")
    g.add_argument("--mass", type=float, default=0.564)
    g.add_argument("--inertia", nargs=3, type=float, default=[5.73e-3, 1.35e-3, 5.43e-3], metavar=("IXX", "IYY", "IZZ"))
    g.add_argument("--filter-hz", type=float, default=10., help="Low-pass of all signals (tailsitterGlobalPhi: 10)")
    g.add_argument("--no-imu-offset", action="store_true", help="Do not fit the IMU offset from the CG")
    g.add_argument("--no-elevon-freestream", action="store_true", help="No Ce_m, Ce_n terms")
    g.add_argument("--buffer-s", type=float, default=1800., help="Flight time buffered for direction changes and the refinement")

    g = p.add_argument_group("return path to the FC (ext_model_mode 1 or 2 on the FC)")
    g.add_argument("--uplink", metavar="TTY", help="Send the final fit to the FC on this serial device (the blackbox "
                   "UART that bbstream_cli reads; opened write-only, settings untouched)")
    g.add_argument("--uplink-updates", action="store_true", help="Also send the fits during the waypoints")
    g.add_argument("--uplink-interval-ms", type=float, default=20., help="Pause after each packet")

    g = p.add_argument_group("output")
    g.add_argument("--out", metavar="JSONL", help="Append every fit as a JSON line")
    g.add_argument("--once", action="store_true", help="Exit after the final fit")
    g.add_argument("--quiet", action="store_true")

    args = p.parse_args(argv)

    #%% check options
    try:
        d0 = "auto" if args.d0 == ["auto"] else tuple(float(v) for v in args.d0)
        if d0 != "auto" and len(d0) != 2:
            raise ValueError("--d0 takes two values or 'auto'")
        wind_dir = "log" if args.wind_dir == ["log"] else tuple(float(v) for v in args.wind_dir)
        if wind_dir != "log" and len(wind_dir) != 3:
            raise ValueError("--wind-dir takes 'log' or N E D")
        cfg = FitConfig(phases=parse_phase_list(args.phases), wind_speeds=parse_grid(args.wind_speeds),
                        phi_grid=parse_grid(args.phi_grid), d0=d0, imu_offset=not args.no_imu_offset,
                        elevon_freestream=not args.no_elevon_freestream, mass=args.mass, inertia=tuple(args.inertia))
    except ValueError as e:
        p.error(str(e))

    fallback = dict(acc_1g=args.acc_1g, high_resolution=args.high_res)

    # cmdline logging and output config
    logger = (lambda *a: None) if args.quiet else (lambda *a: print(*a, file=sys.stderr, flush=True))
    out = open(args.out, "a") if args.out else None
    done = {"final": False}

    uplink = None
    if args.uplink:
        try:
            uplink = Uplink(Uplink.open_tty(args.uplink), interval_s=args.uplink_interval_ms * 1e-3, log=logger)
        except OSError as e:
            p.error(f"--uplink {args.uplink}: {e}")

    def on_result(kind, t, res, ms):
        logger(f"\n[{kind}] t = {t:.2f} s, solved in {ms:.1f} ms\n{res.summary()}")
        fit_id = None
        if uplink is not None and (kind != "update" or args.uplink_updates):
            fit_id = uplink.send(res, final=kind != "update")
        line = json.dumps(dict(kind=kind, t=float(t), solve_ms=ms, wall=time.time(), uplink_fit_id=fit_id,
                               **res.to_dict()))
        if out:
            out.write(line + "\n")
            out.flush()
        else:
            print(line, flush=True)
        if kind in ("final", "end"):
            done["final"] = True

    #%% pipeline factory (the units are given when it is called)
    tracker = PhaseTracker(args.hover_speed, args.hover_rate, args.hover_time)

    def make(units):
        est = Estimator(cfg, wind_dir=wind_dir, wind_speed=args.wind_speed, fit_dir=not args.no_dir_search,
                        max_dir_change_deg=args.max_dir_change, refine=args.refine, buffer_s=args.buffer_s, log=logger)
        return Pipeline(est, units, filter_hz=args.filter_hz, warmup_s=args.warmup, update_every_s=args.update_every,
                        tracker=tracker, on_result=on_result, uplink=uplink, log=logger)

    #%% understand header and units
    t0 = time.perf_counter()
    if args.log:
        source = BflSource(args.log, make(Units.Units()).names, batch=args.batch)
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
                           idle_timeout_s=args.idle_timeout)
    logger(f"units: {units.describe()}")

    #%% make pipeline and feed it blocks
    pipe = make(units)
    t_read = time.perf_counter()
    try:
        for block in source:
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
