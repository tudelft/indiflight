# PyNDIflight simulation for the wind direction estimator (flight/wind_estimator.c):
# (throw and learn, or) take off to 0, 0, -4 in a constant wind, hover, then spin
# on station with the trajectory tracker's spin mode (keyboard 9, then 2/3), in
# one or both yaw directions. With --analyse, the log is decoded afterwards and
# the estimate compared with the true wind direction.
#
# With --trajectory-mode, the spin is the firmware's TRAJECTORY_MODE sequence instead of
# the keys (BOXTRAJECTORY, pos_ctl.c updateTrajectoryMode(): 2 turns each way at 10 s per
# turn, then hold); --trajectory-off-after switches it off early. --switch-transients
# pulses the TRAJECTORY flag shorter than its engage delay where a 3-way selector
# (OFF / TRAJECTORY / WAYPOINT) passes through it, and checks that nothing reacted.
#
# With --waypoints, the craft then flies the waypoint plan of flight/pos_ctl.c
# (WAYPOINT_MODE). With position_waypoints_into_wind = 1 in the profile, the plan
# is turned so that its fast legs are flown into the estimated wind. The log is
# checked for a crash (ground contact, divergence) and the legs for headwind.
#
# Example (after `make TARGET=MOCKUP PROFILE=DarkO_TTH_Opti YES=y`):
#   python support/simulation/windSpinTailsitterSim.py \
#       --sil obj/main/indiflight_MOCKUP.so \
#       --sil-profile-txt configs/profiles/DarkO_TTH_Opti.txt \
#       --throw --no-vis --no-real-time --wind 0 3 0 --analyse
#
# Copyright 2024, 2026 Till Blaha (Delft University of Technology)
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


import numpy as np
from tqdm import tqdm
from argparse import ArgumentParser, ArgumentDefaultsHelpFormatter, ArgumentTypeError
import threading
import os
import sys

from PyNDIflight.crafts import Tailsitter, TailsitterPhiFF, IMU, elevonFreestreamFromPropwash
from PyNDIflight.interfaces import Mocap, IndiflightHIL, IndiflightSITLWrapper, visApp, visData
from PyNDIflight.sim import Sim

SUPPORTED_BAUDS = [
#57600, 115200, # unlikely to work 
500000, 576000, # maybe works
921600, # shown to work
#1000000, 1500000, 2000000, 3000000, # theoretically possible, untested
]

if __name__=="__main__":
    parser = ArgumentParser(formatter_class=ArgumentDefaultsHelpFormatter)
    # required arguments for docker to work
    parser.add_argument("--sil", required=False, type=str, metavar="LIBRARY", default=None, help="Load INDIflight interface as shared library.")
    parser.add_argument("--sil-profile-txt", required=False, type=str, metavar="PROFILE.txt", help="Import these profile settings into the SIL")
    # further arguments
    parser.add_argument("--hil", required=False, type=str, metavar="DEVICE", help="Use INDIflight hardware interface. Use either --hil or --sil")
    parser.add_argument("--hil-baud", required=False, choices=SUPPORTED_BAUDS, type=int, default=921600, help="HIL baudrate ")
    parser.add_argument("--mocap", required=False, nargs=2, metavar=("IP", "PORT"), help="Stream mocap UDP packets to this IP/hostname and port")
    parser.add_argument("--no-vis", required=False, action="store_true", help="Do not launch visualization webserver")
    parser.add_argument("--no-real-time", required=False, action="store_true", help="Run as fast as possible")
    parser.add_argument("--no-sil-log", required=False, action="store_true", help="DO NOT write Indiflight logs into ./logs-mockup")  # enabled by default now
    parser.add_argument("--catapult", required=False, action="store_true", help="Use catapult (sil-only)")
    parser.add_argument("--throw", required=False, action="store_true", help="Use throwing")
    parser.add_argument("--learn", required=False, action="store_true", help="Learn after throw/catapult (sil-only)")
    parser.add_argument("--seed", required=False, type=int, default=None, help="Seed of the IMU noise (numpy), for repeatable runs, e.g. to compare two builds")
    parser.add_argument("--elevon-freestream-scale", required=False, type=float, default=1., metavar="F", help="Scale the elevon freestream effectiveness of the craft (1: elevonFreestreamFromPropwash, the ratio 5491 of indi_tails_freestream)")
    parser.add_argument("--wind", required=False, nargs=3, type=float, default=[0., 3., 0.], metavar=("N", "E", "D"), help="Wind velocity in NED, m/s (where the air moves TO)")
    parser.add_argument("--spin-period", required=False, type=float, default=10., help="Seconds per revolution (rounded to steps of 100/n s, i.e. n key presses)")
    parser.add_argument("--spin-revs", required=False, type=float, default=1.5, help="Revolutions per spin direction")
    parser.add_argument("--spin-dirs", required=False, choices=["pos", "neg", "both", "none"], default="both", help="Yaw direction(s): pos, neg, pos then neg, or none (no spin: hover for --hover-time, then the waypoints)")
    parser.add_argument("--hover-time", required=False, type=float, default=10., help="Seconds after launch before spinning")
    parser.add_argument("--trajectory-mode", required=False, action="store_true", help="Spin with the firmware's TRAJECTORY_MODE sequence (2 turns each way, 10 s per turn) instead of the keys. --spin-* are ignored")
    parser.add_argument("--trajectory-off-after", required=False, type=float, default=None, metavar="S", help="With --trajectory-mode: switch TRAJECTORY_MODE off this many seconds after switching it on")
    parser.add_argument("--switch-transients", required=False, action="store_true", help="Pulse TRAJECTORY_MODE shorter than its engage delay: in the hover before the spin (0.4 s), before the waypoints and after them (--transient-ms), as a 3-way selector passing through it")
    parser.add_argument("--transient-ms", required=False, type=float, default=40., help="Length of the pass-through pulses of --switch-transients")
    parser.add_argument("--waypoints", required=False, action="store_true", help="After the spin, stop it and fly the waypoint plan of pos_ctl.c (WAYPOINT_MODE)")
    parser.add_argument("--aero-plan", required=False, action="store_true", help="Fly only the aero waypoint plan of pos_ctl.c (positionWaypointsAero: 35 m, fast legs at 25 m/s) after --hover-time, without a companion model: implies --waypoints --spin-dirs none and sets position_waypoint_plan=2")
    parser.add_argument("--waypoint-time", required=False, type=float, default=150., help="Longest time in seconds to fly the waypoint plan")
    parser.add_argument("--set", required=False, action="append", default=[], metavar="NAME=VALUE", help="CLI setting applied after the profile was loaded, e.g. learner_mode_fx=6, or pp2.position_max_downwards_accel=1000 for position profile 2, ip2.indi_use_accel_for_thrust=0 for INDI profile 2. Can be repeated")
    parser.add_argument("--summary-json", required=False, type=str, metavar="FILE", help="Write the analysis results (needs --analyse) as JSON")
    parser.add_argument("--ext-model", required=False, type=str, metavar="FITS.jsonl", help="Send the last fit of this aero_id output to the FC as the companion would (uplink on the blackbox RX, flight/ext_model.c; sil only). Set ext_model_mode with --set")
    parser.add_argument("--ext-model-at", required=False, type=float, default=None, metavar="S", help="Sim time to start sending the --ext-model fit (default: when the waypoints start)")
    parser.add_argument("--ext-model-after-waypoints", required=False, type=float, default=None, metavar="S", help="Send the --ext-model fit S seconds after the waypoint plan finished (as the companion after its final fit), then keep flying the plan the applied model starts (ext_model_waypoints) until it is finished, at most --aero-plan-time")
    parser.add_argument("--aero-plan-time", required=False, type=float, default=240., help="With --ext-model-after-waypoints: longest time in seconds for the plan after the model")
    parser.add_argument("--analyse", required=False, action="store_true", help="Decode the log afterwards and print the wind estimate (needs indiflight_log_tools, sil only)")
    args = parser.parse_args()
    if args.seed is not None:
        np.random.seed(args.seed)

    if args.aero_plan:
        args.waypoints = True
        args.spin_dirs = "none"
        args.set.append("position_waypoint_plan=2")
        if args.learn:
            # learner_apply_position_profile switches to the learned position profile (the last one, 2)
            args.set.append("pp2.position_waypoint_plan=2")

    if args.sil and args.hil is not None:
        raise ArgumentTypeError("Cannot have both --hil and --sil")

    if args.hil and args.no_real_time:
        raise ArgumentTypeError("--hil must not be used with --no-real-time")

    if not args.sil and args.catapult:
        raise ArgumentTypeError("--catapult only works for SIL")

    if not args.sil and args.learn:
        raise ArgumentTypeError("--learn only works for SIL")

    if args.catapult and args.throw:
        raise ArgumentTypeError("--catapult and --throw cannot be selected at the same time")

    if args.learn and not args.catapult and not args.throw:
        raise ArgumentTypeError("--learn requires either --catapult or --throw")

    if args.sil:
        if not os.path.isfile(args.sil):
            raise FileNotFoundError("Library not found. Likely you didnt compile it yet. In external/indiflight, run `make TARGET=MOCKUP so`")

        import os
        sys.path.append(os.path.join((os.path.dirname(args.sil)),
                                     "../../src/utils"))
        from indiflight_mockup_interface import flightModeFlags, boxId

    if args.mocap is not None:
        args.mocap_host = args.mocap[0]
        try:
            args.mocap_port = int(args.mocap[1])
        except ValueError:
            raise ArgumentTypeError ("PORT must be integer")


    #%% Generate craft
    # tail = Tailsitter()
    # tail.setInertia(m=0.5, I=np.diag([6e-3, 2e-3, 6.5e-3]))
    # tail.setRotor(0, X=[-0.01, -0.13, -0.07], k=1.e-6, cm=-0.005, wmax=3000., tau=0.03, kESC=0.5, I=2e-6) # RR
    # tail.setRotor(1, X=[-0.01, +0.13, -0.07], k=1.e-6, cm=+0.005, wmax=3000., tau=0.03, kESC=0.5, I=2e-6) # FR

    tail = TailsitterPhiFF() # with the freestream elevon effectiveness (elevonFreestreamFromPropwash)
    tail.setInertia(m=0.564, I=np.diag([5.73e-3, 1.35e-3, 5.43e-3]))

    # with d0 only for yaw
    # tail.setRotor(0, X=[5.831e-03, -1.269e-01, -7.000e-02], ax=[2.661e-02, 0.000e+00, -9.996e-01], k=1.238e-6, cm=-6.639e-3, wmax=3000., tau=0.03, kESC=0.5, I=3.338e-6) # RR
    # tail.setRotor(1, X=[5.831e-03, +1.269e-01, -7.000e-02], ax=[2.661e-02, 0.000e+00, -9.996e-01], k=1.238e-6, cm=+6.639e-3, wmax=3000., tau=0.03, kESC=0.5, I=3.338e-6) # FR

    # phi theory coefficients
    # phi = 5.024e-03
    # Phi = np.array([
    #     [+2.735e-01,          0, +3.644e-02,          0, -1.951e-04,          0],
    #     [         0, +3.104e-02,          0, +1.414e-03,          0, -4.235e-03],
    #     [+3.644e-02,          0, +3.924e-02,          0, +8.971e-05,          0],
    #     [         0, +1.414e-03,          0, +8.162e-04,          0, +7.459e-04],
    #     [-1.951e-04,          0, +8.971e-05,          0, +8.788e-04,          0],
    #     [         0, -4.235e-03,          0, +7.459e-04,          0, +3.201e-03],
    # ], dtype=np.float32)

    # # elevon contribution
    # d0 = np.array([-1.042e-01, +1.022e-01], dtype=np.float32)
    # cd = np.array([-6.258e-07,          0,          0,          0, -2.381e-08, -7.286e-08], dtype=np.float32)
    # cdd = np.array([         0,          0,          0,          0, -1.958e-03,          0], dtype=np.float32)
    # cddd = np.array([         0,          0,          0,          0,          0,          0], dtype=np.float32)

    # with d0 for all, but cmww=0, seems to be better
    # Cxu, Czu and Czw (x-z block) from the outdoor flights instead (aeroIdTwoLogs.py, 2026-12-04
    # flight 2 + 2026-10-30 forward flight, pitot wind). The fit above had Cxu +3.106e-01,
    # Czu +4.148e-02, Czw +4.465e-02: CLa about 6.4/rad on the 0.49 m x 0.135 m wing, above 2 pi.
    # Czw (axial force, along the rotor axis) is hardly identifiable in flight (same direction as the
    # thrust loss with axial inflow); the controllers don't use it (pos_att_df.c)
    phi = 3.297e-1
    Phi = np.array([
        [+9.550e-02,          0, +7.800e-03,          0, -1.613e-04,          0],
        [         0, +3.603e-02,          0, +1.355e-03,          0, -3.538e-03],
        [+7.800e-03,          0, +1.400e-02,          0, +1.951e-04,          0],
        [         0, +1.355e-03,          0, +8.290e-04,          0, +7.494e-04],
        [-1.613e-04,          0, +1.951e-04,          0, +4.093e-04,          0],
        [         0, -3.538e-03,          0, +7.494e-04,          0, +2.790e-03],
    ], dtype=np.float32)

    cd = np.array([-7.032e-07,          0,          0,          0, -1.835e-08, -6.047e-08], dtype=np.float32)
    cdd = np.array([         0,          0,          0,          0, -1.412e-03,          0], dtype=np.float32)
    cddd = np.array([         0,          0,          0,          0, -2.201e-05,          0], dtype=np.float32)
    d0 = np.array([-3.618e-01, -1.540e-01], dtype=np.float32)

    tail.setPhiModel(phi, Phi)
    tail.setWind(args.wind)
    tail.setElevonModel(cd, cdd, cddd, args.elevon_freestream_scale * elevonFreestreamFromPropwash(cd, k=1.413e-06), d0)

    tail.setRotor(0, X=[1.104e-02, -1.064e-01, -7.000e-02], ax=[1.558e-01, 0.000e+00, -9.878e-01], k=1.413e-06, cm=-6.938e-04, wmax=3000., tau=0.03, kESC=0.5, I=2.842e-6) # RR
    tail.setRotor(1, X=[1.104e-02, +1.064e-01, -7.000e-02], ax=[1.558e-01, 0.000e+00, -9.878e-01], k=1.413e-06, cm=+6.938e-04, wmax=3000., tau=0.03, kESC=0.5, I=2.842e-6) # FR


    inertia_ratios = np.array([(tail.I[2,2] - tail.I[1,1]) / tail.I[0,0],
                               (tail.I[0,0] - tail.I[2,2]) / tail.I[1,1],
                               (tail.I[1,1] - tail.I[0,0]) / tail.I[2,2]])
    print(f"Craft inertia ratios: {inertia_ratios}") # [ 0.74999994 -0.25000003 -0.6153846]


    #%% craft interfaces
    imu = IMU(tail, r=[-3.580e-02, -3.827e-03, +5.630e-03], qBody=[0.707, 0., 0.707, 0.], accStd=0.08, gyroStd=0.08)
    # imu = IMU(tail, r=[-3.580e-02, -3.827e-03, +5.630e-03], qBody=[0.707, 0., 0.707, 0.], accStd=0.0, gyroStd=0.0)
    # imu = IMU(tail, r=[0, 0, 0], qBody=[0.707, 0., 0.707, 0.], accStd=0.0, gyroStd=0.0)

    mocap = Mocap(tail, args.mocap_host, args.mocap_port) if args.mocap else None
    hil = IndiflightHIL(tail, imu, device=args.hil, baud=args.hil_baud) if args.hil else None
    sil = IndiflightSITLWrapper(tail, imu, args.sil, Nr=tail.Nr, Ns=tail.Ns) if args.sil else None


    #%% indiflight configuration, if software in the loop
    if sil is not None:
        sil.mockup.load_profile( args.sil_profile_txt ) if args.sil_profile_txt else None
        for setting in args.set:
            name, value = setting.split("=", 1)
            name = name.strip()
            profile_cmd = None
            # pp2.position_max_downwards_accel: setting of position profile 2; ip2.indi_use_accel_for_thrust: INDI profile 2
            if name[:2] in ("pp", "ip") and "." in name:
                prefix, name = name.split(".", 1)
                profile_cmd = ("positionprofile" if prefix[:2] == "pp" else "indiprofile", int(prefix[2:]))
            if profile_cmd is not None:
                sil.mockup.issueCliCommand(f"{profile_cmd[0]} {profile_cmd[1]}")
            sil.mockup.issueCliCommand(f"set {name} = {value.strip()}")
            if profile_cmd is not None:
                sil.mockup.issueCliCommand(f"{profile_cmd[0]} 0")
        if args.set:
            # save and re-init, so that the runtime copies (posRuntime, indiRun, ...) use the new settings.
            # Without this, only the stored settings (and the log header) change.
            sil.mockup.saveConfig()
        sil.mockup.setLogging( not args.no_sil_log )
        sil.mockup.initUros()

        sil.sendMocap()
        sil.mockup.sendPositionSetpoint( [0., 0., -4.], 0. )
        sil.mockup.enableFlightMode(flightModeFlags.ANGLE_MODE | flightModeFlags.POSITION_MODE)

        if args.catapult:
            sil.mockup.enableFlightMode(flightModeFlags.CATAPULT_MODE)
        elif args.throw:
            sil.mockup.enableRxBox(boxId.BOXTHROWTOARM)
            sil.mockup.enableRxBox(boxId.BOXARM)


    #%% initial conditions
    tail.setPose(x=[0, -3.5, -0.1], q=[0.707, 0., 0., 0.707])
    # tail.setPose(x=[0., 0., -0.1], q=[0.707, 0., 0.707, 0.])
    # tail.setPose(x=[0., 0., -20.1], q=[0, -0.707, 0., 0.707])
    # tail.setPose(x=[0., 0., -0.1], q=[0, 0, 0, 1.])
    tail.setTwist(v=[0., 0., 0.], w=[0., 0., 0.])

    sim = Sim(tail, imu, mocap, hil, sil)

    if not args.no_vis:
        print("\n\n##########################################\n")
        print(f"Welcome to the sim -- Starting visualization at http://localhost:5000")
        visThread = threading.Thread(target=visApp.run, daemon=True, kwargs={'host':'0.0.0.0'})
        visThread.start( )

    if args.throw:
        tail.throw(height=6.,
                 #wB=[1., -1., 2.], # approx body rotation in rad/s
                 #vHorz=[3., 0.], # final speed in x-y-plane in m/s
                 wB=[-0., -4., 0.], # approx body rotation in rad/s
                 vHorz=[0., 2.], # final speed in x-y-plane in m/s
                 #wB=[2., -4., 3.], # approx body rotation in rad/s
                 #vHorz=[0., 0.], # final speed in x-y-plane in m/s
                 at_time=6.5)

    #%% run loop
    t_launch = 6.5 if args.throw else 2.5 # throw time / arming time
    SPIN_KEY_RATE = 2.*np.pi/100. # rad/s per press of '3'/'2' (TT_SPIN_RATE_STEP*0.5)
    spin_presses = max(1, int(round(2.*np.pi/args.spin_period / SPIN_KEY_RATE)))
    spin_rate = spin_presses * SPIN_KEY_RATE
    spin_dirs = {"pos": [+1], "neg": [-1], "both": [+1, -1], "none": []}[args.spin_dirs]
    spin_time = args.spin_revs * 2.*np.pi / spin_rate # per direction
    dt = 0.000125 # 8kHz
    t_spin = t_launch + args.hover_time
    if args.trajectory_mode:
        TRAJ_ENGAGE_DELAY = 0.5 # s, TRAJECTORY_ENGAGE_DELAY_US
        spin_rate = 2.*np.pi/10. # TRAJECTORY_SPIN_RATE
        spin_dirs = [+1, -1]
        spin_time = 2. * 2.*np.pi / spin_rate # TRAJECTORY_SPIN_REVS per direction
        if args.trajectory_off_after is not None:
            spin_time = min(spin_time, max(0., args.trajectory_off_after - TRAJ_ENGAGE_DELAY) / 2.)
        spin_time += TRAJ_ENGAGE_DELAY / 2. # timing only: t_spin_end is when the sequence should be over
    t_spin_end = t_spin + len(spin_dirs) * spin_time
    T = t_spin_end + 2. # s
    if args.waypoints:
        if sil is None:
            raise ArgumentTypeError("--waypoints only works for SIL")
        T = t_spin_end + 2. + args.waypoint_time
        if args.ext_model_after_waypoints is not None:
            T += args.ext_model_after_waypoints + args.aero_plan_time
    t_waypoints = t_spin_end + 2. # s
    waypoints_on = False
    waypoints_done_t = None
    aero_on_t = None    # --ext-model-after-waypoints: WAYPOINT_MODE on again (the plan of the applied model)
    aero_done_t = None
    traj_on_t = None    # --trajectory-mode: TRAJECTORY_MODE switched on
    traj_done_t = None  # the firmware switched it off (sequence done), or we did
    pulses = []         # --switch-transients: (t_on, t_off) of the pass-through pulses
    pulse_off_t = None  # end of the running pulse
    pulse_due = []      # start times of the pulses still to come (before waypoints / after them: added when known)
    if args.switch_transients:
        if sil is None:
            raise ArgumentTypeError("--switch-transients only works for SIL")
        pulse_due.append((t_spin - 3., 0.4)) # in the hover: just below the engage delay
    trace = [] # t, position, velocity, wind, quaternion, airspeed (every 10 ms)
    dt_rt = None if args.no_real_time else 1*dt
    armed = False
    spin_phase = -1 # index into spin_dirs, -1: not started
    stopped = False
    w = np.asarray(args.wind)
    wind_from = np.degrees(np.arctan2(-w[1], -w[0])) % 360.

    # uplink of a model, as aero_id --uplink would do it: paced packets, resent until the FC acks
    ext = None
    if args.ext_model and sil is not None:
        import ctypes as ct
        import json
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "companion", "aero_id"))
        from aero_id import uplink as UL
        with open(args.ext_model) as f:
            rec = [json.loads(line) for line in f if line.strip()][-1]
        fit_id = 1000
        packets = UL.block_packets(UL.encode_block(UL.params_from_result(UL.result_from_json(rec)),
                                                   UL.FLAG_WIND | UL.FLAG_FINAL), fit_id)
        lib = sil.mockup.lib
        lib.extModelMockupRx.argtypes = [ct.c_char_p, ct.c_int]
        lib.extModelId.restype = ct.c_uint16
        lib.extModelStatus.restype = ct.c_int
        ext_at = args.ext_model_at if args.ext_model_at is not None else t_waypoints
        if args.ext_model_after_waypoints is not None:
            ext_at = np.inf  # set when the waypoints are finished
        ext = dict(fit_id=fit_id, packets=packets, at=ext_at,
                   next_t=None, k=0, sends=0, ack_t=None, status=None, last=(None, None), events=[])
        print(f"ext model: fit {fit_id} ({rec.get('kind')} at t = {rec.get('t', 0):.1f} s of {args.ext_model}), "
              f"{len(packets)} packets, sent from t = {ext['at']:.1f} s" if np.isfinite(ext['at']) else
              f"{len(packets)} packets, sent {args.ext_model_after_waypoints:.1f} s after the waypoints")
    print(f"Wind {w} m/s, from {wind_from:.1f} deg; spin {2.*np.pi/spin_rate:.1f} s/rev, {args.spin_revs} revs per direction {spin_dirs}")
    for i in tqdm(range(int(T / dt)), target_looptime=dt_rt):
        if args.learn and sim.t > 3.0:
            sil.mockup.enableFlightMode(flightModeFlags.LEARNER_MODE) if sil else None

        if not args.throw and sim.t > 2.5 and not armed:
            sil.mockup.arm() if sil else None
            armed = True

        if sil is not None and args.switch_transients:
            if pulse_off_t is not None and sim.t >= pulse_off_t:
                sil.mockup.disableFlightMode(flightModeFlags.TRAJECTORY_MODE)
                pulse_off_t = None
            elif pulse_off_t is None and pulse_due and sim.t >= pulse_due[0][0]:
                length = pulse_due.pop(0)[1]
                print(f"\nt={sim.t:.2f}s: TRAJECTORY pulse {1e3*length:.0f} ms")
                sil.mockup.enableFlightMode(flightModeFlags.TRAJECTORY_MODE)
                pulses.append((sim.t, sim.t + length))
                pulse_off_t = sim.t + length

        if sil is not None and args.trajectory_mode:
            fw_traj = bool(sil.mockup.flightModeFlags.value & flightModeFlags.TRAJECTORY_MODE)
            if traj_on_t is None and sim.t > t_spin:
                print(f"\nt={sim.t:.1f}s: TRAJECTORY on")
                sil.mockup.enableFlightMode(flightModeFlags.TRAJECTORY_MODE)
                traj_on_t = sim.t
            elif traj_on_t is not None and traj_done_t is None:
                if args.trajectory_off_after is not None and sim.t >= traj_on_t + args.trajectory_off_after:
                    print(f"\nt={sim.t:.1f}s: TRAJECTORY switched off")
                    sil.mockup.disableFlightMode(flightModeFlags.TRAJECTORY_MODE)
                    traj_done_t = sim.t
                elif i % 80 == 0 and not fw_traj:
                    print(f"\nt={sim.t:.1f}s: TRAJECTORY done (switched off by the firmware)")
                    traj_done_t = sim.t
            if traj_done_t is not None and not waypoints_on:
                t_waypoints = traj_done_t + 2.
        elif sil is not None:
            phase = int((sim.t - t_spin) // spin_time) if sim.t > t_spin else -1
            if (phase != spin_phase) and (0 <= phase < len(spin_dirs)):
                d = spin_dirs[phase]
                prev = spin_dirs[phase-1] if phase > 0 else 0
                if phase == 0:
                    sil.mockup.sendKeyboard('9') # spin mode at the current position, resets the estimator
                print(f"\nt={sim.t:.1f}s: spin {'+' if d > 0 else '-'}")
                for _ in range(spin_presses * abs(d - prev)):
                    sil.mockup.sendKeyboard('3' if d > prev else '2')
                spin_phase = phase
            if not stopped and spin_dirs and phase >= len(spin_dirs):
                print(f"\nt={sim.t:.1f}s: spin done")
                sil.mockup.sendKeyboard('4') # stop spin, the estimator holds its estimate
                stopped = True

        if ext is not None and sim.t >= ext["at"] and i % 80 == 0:  # every 10 ms
            ack = (int(lib.extModelId()), int(lib.extModelStatus()))
            if ack != ext["last"]:
                ext["events"].append((round(sim.t, 3), ack[0], ack[1]))
                print(f"\nt={sim.t:.2f}s: ext model ack: id {ack[0]}, status {UL.STATUS.get(ack[1], ack[1])}")
                ext["last"] = ack
            if ext["ack_t"] is None and ack[0] == ext["fit_id"] and (ack[1] in UL.STATUS_ACCEPTED or ack[1] >= 16):
                ext["ack_t"], ext["status"] = sim.t, ack[1]
            if ext["ack_t"] is None:
                if ext["k"] < len(ext["packets"]):
                    if i % 160 == 0:  # one packet per 20 ms
                        pkt = ext["packets"][ext["k"]]
                        lib.extModelMockupRx(pkt, len(pkt))
                        ext["k"] += 1
                elif ext["next_t"] is None:
                    ext["next_t"] = sim.t + 0.5  # resend after 0.5 s without an ack
                    ext["sends"] += 1
                elif sim.t >= ext["next_t"]:
                    ext["k"], ext["next_t"] = 0, None

        if args.waypoints and sil is not None:
            if args.switch_transients and not waypoints_on and len(pulses) == 1 and not pulse_due \
                    and sim.t > t_waypoints - args.transient_ms * 1e-3 and (not args.trajectory_mode or traj_done_t is not None):
                pulse_due.append((sim.t, args.transient_ms * 1e-3)) # selector OFF -> WAYPOINT passes TRAJECTORY
            if not waypoints_on and sim.t > t_waypoints and pulse_off_t is None and (len(pulses) != 1 or not args.switch_transients):
                print(f"\nt={sim.t:.1f}s: waypoints")
                sil.mockup.enableFlightMode(flightModeFlags.WAYPOINT_MODE)
                waypoints_on = True
            elif waypoints_on and waypoints_done_t is None and i % 800 == 0 \
                    and not (sil.mockup.flightModeFlags.value & flightModeFlags.WAYPOINT_MODE):
                waypoints_done_t = sim.t # firmware switches the mode off when the plan is finished
                print(f"\nt={sim.t:.1f}s: waypoints finished")
                if ext is not None and args.ext_model_after_waypoints is not None:
                    ext["at"] = sim.t + args.ext_model_after_waypoints
                if args.switch_transients:
                    # selector WAYPOINT -> OFF passes TRAJECTORY
                    pulse_due.append((sim.t + 1., args.transient_ms * 1e-3))
            if waypoints_done_t is not None and args.ext_model_after_waypoints is not None and i % 800 == 0:
                fw_wp = bool(sil.mockup.flightModeFlags.value & flightModeFlags.WAYPOINT_MODE)
                if aero_on_t is None and fw_wp:
                    aero_on_t = sim.t
                    print(f"\nt={sim.t:.1f}s: waypoints on again (plan of the applied model)")
                elif aero_on_t is not None and aero_done_t is None and not fw_wp:
                    aero_done_t = sim.t
                    print(f"\nt={sim.t:.1f}s: plan of the applied model finished")
            if waypoints_done_t is not None and sim.t > waypoints_done_t + 3. \
                    and (args.ext_model_after_waypoints is None or ext is None
                         or (aero_done_t is not None and sim.t > aero_done_t + 3.)):
                break
            if not np.all(np.isfinite(tail.xI)):
                print(f"\nt={sim.t:.1f}s: state is NaN, stopping")
                break

        if i % 80 == 0:
            trace.append(np.concatenate(([sim.t], tail.xI, tail.vI, tail.windI, tail.q, tail.vBa)))

        sim.tick(dt)

    #%% analysis
    summary = {"wind_ned": [float(x) for x in w], "wind_from_deg": float(wind_from), "learn": bool(args.learn),
               "waypoints_done_t": waypoints_done_t, "aero_plan_on_t": aero_on_t, "aero_plan_done_t": aero_done_t,
               "settings": list(args.set), "waypoints": bool(args.waypoints)}
    log_df = None  # the decoded log, only with --analyse
    if args.analyse and sil is not None and not args.no_sil_log:
        import glob
        sil.mockup.disarm() # flushes the log
        from indiflight_log_tools import IndiflightLog
        logfile = sorted(glob.glob("logs-mockup/LOG*.BFL"))[-1]
        log = IndiflightLog(logfile)
        d = log.data
        log_df = d
        # timeS starts at 0 with the first frame; simT is the time of the simulation (the SIL clock
        # is the simulation clock, raw time is in us since its start)
        log_df["simT"] = log_df["timeS"] + 1e-6 * float(log.raw["time"].iloc[0])
        r = d[d["wind_state"] > 0].iloc[-1] # the estimator resets at disarm
        state = int(r["wind_state"])
        est = np.degrees(r["wind_dir"]) % 360.
        err = (est - wind_from + 180.) % 360. - 180.
        summary.update(logfile=logfile, wind_state=state, wind_est_deg=float(est), wind_est_error_deg=float(err),
                       wind_est_std_deg=float(np.degrees(r['wind_dir_std'])),
                       wind_tilt_deg=float(np.degrees(np.arcsin(min(1., np.hypot(r['wind_tilt[0]'], r['wind_tilt[1]']))))))
        print(f"\n{logfile}: wind_state {state} (valid +: {bool(state & 2)}, -: {bool(state & 4)})")
        print(f"  wind from: true {wind_from:.1f} deg, estimated {est:.1f} +- {np.degrees(r['wind_dir_std']):.1f} deg (error {err:+.1f})")
        print(f"  tilt {np.degrees(np.arcsin(min(1., np.hypot(r['wind_tilt[0]'], r['wind_tilt[1]'])))):.1f} deg, "
              f"body bias fwd {r['wind_bias[0]']:+.3f} right {r['wind_bias[1]']:+.3f}, "
              f"swept +{np.degrees(r['wind_swept[0]']):.0f} / -{np.degrees(r['wind_swept[1]']):.0f} deg")

    #%% TRAJECTORY_MODE sequence and the switch transients (needs --analyse)
    if log_df is not None and (args.trajectory_mode or args.switch_transients):
        d = log_df
        ts = d["simT"].to_numpy()
        tt = d["tt_active"].to_numpy().astype(int)
        sp = d[["posSp[0]", "posSp[1]", "posSp[2]"]].to_numpy()
        fcp = d["fc_phase"].to_numpy().astype(int)
        wst = d["wind_state"].to_numpy().astype(int)
        wdir = d["wind_dir"].to_numpy()
        on = np.flatnonzero(np.diff(tt) > 0) + 1
        off = np.flatnonzero(np.diff(tt) < 0) + 1
        print("\n--- trajectory / switch transients ---")
        print(f"tracker runs (tt_active rising edges): {len(on)} at t = {[round(float(ts[k]), 2) for k in on]}, "
              f"ends at t = {[round(float(ts[k]), 2) for k in off]}")
        summary.update(tt_runs=int(len(on)), tt_on_s=[float(ts[k]) for k in on], tt_off_s=[float(ts[k]) for k in off])
        if args.trajectory_mode and len(on):
            k0 = on[0]
            k1 = off[0] if len(off) else len(ts) - 1
            run = slice(k0, k1)
            # heading turned, from the craft's hover attitude in the trace: yaw of the body x axis
            # projected to the horizontal (tailsitter in hover: x axis up, so use the -z body axis = belly/forward)
            tr = np.array(trace)
            q = tr[:, 10:14] # w x y z, body to NED
            def rot(qq, v):
                w, x, y, z = qq.T
                R = np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                              [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                              [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]]).transpose(2, 0, 1)
                return R @ v
            fwd = rot(q, np.array([0., 0., -1.]))
            psi = np.unwrap(np.arctan2(fwd[:, 1], fwd[:, 0]))
            m = (tr[:, 0] >= ts[k0]) & (tr[:, 0] <= ts[k1])
            turned = np.degrees(psi[m] - psi[m][0])
            dur = float(ts[k1] - ts[k0])
            drift = float(np.max(np.hypot(*(sp[run, :2] - sp[k0, :2]).T)))
            print(f"run: {dur:.1f} s (sequence 40 s), heading turned: max {turned.max():+.0f} deg, min {turned.min():+.0f} deg, "
                  f"at the end {turned[-1]:+.0f} deg; setpoint moved {drift:.3f} m during the run")
            after = (ts > ts[k1]) & (ts < ts[k1] + 2.)
            hold_moved = float(np.max(np.hypot(*(sp[after, :2] - sp[k1, :2]).T))) if after.any() else float('nan')
            print(f"after the run: tt_active {int(tt[after].max()) if after.any() else -1}, setpoint moved {hold_moved:.3f} m in 2 s (hold)")
            m3 = (tr[:, 0] >= ts[k0]) & (tr[:, 0] <= ts[k1] + 3.)
            settled = float(np.degrees(psi[m3][-1] - psi[m][0]))
            print(f"heading 3 s after the run: {settled:+.0f} deg from the start heading")
            summary.update(traj_run_s=dur, traj_turned_max_deg=float(turned.max()), traj_turned_min_deg=float(turned.min()),
                           traj_turned_end_deg=float(turned[-1]), traj_heading_3s_after_deg=settled, traj_hold_moved_m=hold_moved)
        for (t_on, t_off) in pulses:
            w = (ts >= t_on - 0.05) & (ts <= t_off + 0.6) # through the engage delay
            if args.waypoints and waypoints_on and abs(t_off - t_waypoints) < 0.1:
                w = (ts >= t_on - 0.05) & (ts <= t_off) # waypoints start right after this pulse
            if not w.any():
                print(f"pulse at t={t_on:.2f}: not in the log")
                continue
            k = np.flatnonzero(w)
            dsp = float(np.max(np.linalg.norm(sp[k] - sp[k[0]], axis=1)))
            same = dict(tt_active=bool(np.all(tt[k] == tt[k[0]])), fc_phase=bool(np.all(fcp[k] == fcp[k[0]])),
                        wind_state=bool(np.all(wst[k] == wst[k[0]])), wind_dir=bool(np.all(wdir[k] == wdir[k[0]])))
            ok = all(same.values()) and dsp < 0.01
            print(f"pulse t={t_on:.2f}..{t_off:.2f} s: {'OK' if ok else 'REACTED'} (setpoint moved {dsp:.4f} m, unchanged: {same})")
            summary.setdefault("pulses", []).append(dict(t_on=float(t_on), t_off=float(t_off), ok=bool(ok), setpoint_moved_m=dsp, **same))
        if len(on):
            # the wind estimate is reset only when a spin starts: after the (first) run it must stay
            k1 = off[0] if len(off) else len(ts) - 1
            later = ts > ts[k1] + 0.1
            if later.any():
                print(f"wind estimate after the run: wind_dir constant {bool(np.all(wdir[later] == wdir[later][0]))}, "
                      f"wind_state values {sorted(set(wst[later].tolist()))}")

    #%% waypoint flight: crash check and headwind
    if args.waypoints and sil is not None:
        tr = np.array(trace)
        t_wp = tr[:, 0] >= t_waypoints
        wp = tr[t_wp]
        print("\n--- waypoint flight ---")
        if len(wp) == 0:
            print("no waypoint data")
        else:
            x, v, q, va = wp[:, 1:4], wp[:, 4:7], wp[:, 10:14], wp[:, 14:17]
            finite = bool(np.all(np.isfinite(tr[:, 1:])))
            zmax = np.nanmax(wp[:, 3])
            xy_far = np.nanmax(np.hypot(x[:, 0], x[:, 1]))
            aero = aero_on_t is not None or args.aero_plan
            zmin = np.nanmin(wp[:, 3])
            # the aero plan spans 200 m at 35 m altitude (heightTolerance 20 m): further or higher is a fly-away
            crashed = (not finite) or zmax > -0.2 or xy_far > (250. if aero else 30.) or (aero and -zmin > 60.)
            summary.update(crashed=bool(crashed), min_height_m=float(-zmax), max_dist_from_origin_m=float(xy_far),
                           plan_finished=waypoints_done_t is not None,
                           plan_time_s=float(waypoints_done_t - t_waypoints) if waypoints_done_t is not None else None,
                           flight_time_s=float(wp[-1, 0] - wp[0, 0]))
            print(f"crashed: {crashed} (finite {finite}, lowest point {-zmax:.2f} m above ground, highest {-zmin:.1f} m, farthest from origin {xy_far:.1f} m)")
            print(f"flight time {wp[-1, 0] - wp[0, 0]:.1f} s, plan finished: {waypoints_done_t is not None}")
            speed = np.hypot(v[:, 0], v[:, 1])
            fast = speed > 6.
            summary.update(max_ground_speed=float(speed.max()), max_airspeed=float(np.linalg.norm(va, axis=1).max()))
            air = np.linalg.norm(va, axis=1)
            t_fast_air = float(np.sum(np.diff(wp[:, 0])[air[:-1] > 18.]))
            summary.update(time_airspeed_above_18_s=t_fast_air)
            print(f"airspeed above 18 m/s for {t_fast_air:.1f} s")
            print(f"max ground speed {speed.max():.1f} m/s, max airspeed {np.linalg.norm(va, axis=1).max():.1f} m/s, altitude {-x[:, 2].min():.2f}..{-x[:, 2].max():.2f} m")
            if np.any(fast):
                brg = np.degrees(np.arctan2(v[fast, 1], v[fast, 0])) % 360.
                off = (brg - wind_from + 180.) % 360. - 180.
                summary.update(headwind_median_deg=float(np.median(off)), headwind_within_20deg_pct=float(100.*np.mean(np.abs(off) < 20.)))
                print(f"fast legs ({fast.sum()} samples): ground track bearing relative to the wind-from direction: median {np.median(off):+.1f} deg, "
                      f"within 20 deg: {100.*np.mean(np.abs(off) < 20.):.0f} %")
            else:
                print("never faster than 6 m/s")

        # what the plan did, from the log (needs --analyse): waypoint switches and the distance to the active waypoint
        if args.waypoints and len(wp) > 0 and log_df is not None:
            lw = log_df[log_df["simT"] >= t_waypoints]
            sp = lw[["posSp[0]", "posSp[1]", "posSp[2]"]].to_numpy()
            ps = lw[["pos[0]", "pos[1]", "pos[2]"]].to_numpy()
            # origin of the plan: the first waypoint is put where the craft is when the plan starts
            kw = np.flatnonzero(lw["fc_phase"].to_numpy().astype(int) & (1 << 11))
            if len(kw):
                k = kw[0]
                print(f"plan start at t={lw['simT'].iloc[k]:.2f} s: craft at N {ps[k, 0]:+.2f} E {ps[k, 1]:+.2f} D {ps[k, 2]:+.2f} m, "
                      f"first setpoint N {sp[k, 0]:+.2f} E {sp[k, 1]:+.2f} D {sp[k, 2]:+.2f} m "
                      f"(height of the plan from then on: {np.unique(np.round(sp[k:, 2], 2))} m)")
                summary.update(plan_start_pos=[float(x) for x in ps[k]], plan_first_sp=[float(x) for x in sp[k]],
                               plan_heights=[float(x) for x in np.unique(np.round(sp[k:, 2], 2))])
            switches = np.flatnonzero(np.linalg.norm(np.diff(sp, axis=0), axis=1) > 0.05) + 1
            hdist = np.hypot(*(sp - ps)[:, :2].T)
            t_end = lw["simT"].to_numpy()
            last = t_end > t_end[-1] - 5.
            summary.update(waypoint_switches=int(len(switches)), last_switch_s=float(t_end[switches[-1]] - t_waypoints) if len(switches) else None,
                           final_dist_m=float(hdist[last].mean()), height_err_max_m=float(np.abs((sp - ps)[:, 2]).max()),
                           height_err_rms_m=float(np.sqrt(np.mean((sp - ps)[:, 2]**2))))
            print(f"waypoint switches in the log: {len(switches)} (16 in a full plan, 15 switches); last switch at t={t_end[switches[-1]] - t_waypoints:.1f} s after start" if len(switches) else "no waypoint switch in the log")
            last = t_end > t_end[-1] - 5.
            print(f"last 5 s: horizontal distance to the active waypoint {hdist[last].mean():.2f} m (tolerance 0.5), height error {np.abs((sp - ps)[last, 2]).mean():.2f} m")
            print(f"height error over the whole flight: max {np.abs((sp - ps)[:, 2]).max():.2f} m, rms {np.sqrt(np.mean((sp - ps)[:, 2]**2)):.2f} m")

    if ext is not None:
        summary.update(ext_model_fit_id=ext["fit_id"], ext_model_status=ext["status"], ext_model_sends=ext["sends"] + 1,
                       ext_model_ack_s=None if ext["ack_t"] is None else round(ext["ack_t"] - ext["at"], 3),
                       ext_model_events=ext["events"])
        print(f"ext model: {'acked' if ext['ack_t'] else 'NOT acked'}, status {ext['status']}, "
              f"{summary['ext_model_ack_s']} s after the first packet")

    if args.summary_json:
        import json
        with open(args.summary_json, "w") as f:
            json.dump(summary, f, indent=1)
