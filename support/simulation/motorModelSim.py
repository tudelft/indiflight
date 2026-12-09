"""Inner-loop accuracy under an imperfect learned motor model, in the MOCKUP
library with the HexDemo_post_fix hexarotor (same craft as exampleHexSim.py).

The craft is thrown, learns its model (throw-and-learn query), then flies a
sequence of position and yaw steps. The true motors deviate from the model the
learner can identify:

  - steady state  omega = v * wmax * sqrt(kESC u^2 + (1 - kESC) u) (--kesc;
    the learner's a d + b sqrt(d) + c fits kESC = 0 and 1 exactly),
    u = idle + (1 - idle) d (ESC idle as on the real ESC path),
    so the probe (up to ~50 % command) has to extrapolate to omega_max
  - falling edges are slower than rising ones (--tau-fall-ratio)
  - battery: v = 1 - discharge * t / T - sag * mean(u^1.5), i.e. sag from
    the current of all motors plus a slow discharge
  - rpm telemetry noise and delay

One run:
    python support/simulation/motorModelSim.py run LIB PROFILE OUTDIR \\
        --cli "set indi_use_rpm_ctl = 1" ...

Writes OUTDIR/truth.npz (sim side) and the blackbox log OUTDIR/logs-mockup/.
Each run uses its own working directory (eeprom.bin and logs are written to
the current directory). Analysis: motorModelSimAnalysis.py.
"""
import sys, os, ctypes as ct
import numpy as np
from argparse import ArgumentParser
from collections import deque

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
sys.path.insert(0, os.path.join(ROOT, "support/simulation"))
sys.path.insert(0, os.path.join(ROOT, "src/utils"))

import PyNDIflight.crafts as crafts
from PyNDIflight.crafts import MultiRotor, IMU
from PyNDIflight.interfaces import IndiflightSITLWrapper
from PyNDIflight.sim import Sim
from indiflight_mockup_interface import flightModeFlags, boxId

# hexarotor of exampleHexSim.py / HexDemo_post_fix.txt
G1_FZ = 7.00
G1_ROLL = 495.5 / np.sin(np.pi/3)
G1_PITCH = 573.7
G1_YAW = 20.67
G2_YAW = 1e-4
OMEGA_MAX = 37000. / 60. * 2.*np.pi
TAU = 0.025
K_ESC = 0.5
ESC_IDLE = 0.055

# battery state, read by the patched motor model
BAT = {"v": 1.0, "fall": 1.0}


def motorModelTruth(u, kESC, wmax, w, tau):
    wc = BAT["v"] * wmax * np.sqrt(np.maximum(kESC*u*u + (1. - kESC)*u, 0.))
    tauEff = np.where(wc >= w, tau, tau * BAT["fall"])
    return (wc - w) / tauEff


crafts.motorModel = motorModelTruth  # MultiRotor.tick looks it up in its module


def trueSlope(d, v, kESC=K_ESC):
    """d omega_ss / d d of the true motor at command d, battery factor v"""
    u = ESC_IDLE + (1. - ESC_IDLE) * np.clip(d, 0., 1.)
    g = kESC*u*u + (1. - kESC)*u
    return v * OMEGA_MAX * (2.*kESC*u + 1. - kESC) / (2.*np.sqrt(np.maximum(g, 1e-6))) * (1. - ESC_IDLE)


def trueOmegaSS(d, v, kESC=K_ESC):
    u = ESC_IDLE + (1. - ESC_IDLE) * np.clip(d, 0., 1.)
    return v * OMEGA_MAX * np.sqrt(np.maximum(kESC*u*u + (1. - kESC)*u, 0.))


# position (NED) and yaw steps after the learning, every STEP_S seconds
WAYPOINTS = [
    ([ 2.0,  0.0, -2.0],  0.0),
    ([-2.0,  1.5, -1.5],  1.5),
    ([ 0.0, -2.0, -3.0], -1.0),
    ([ 1.5,  1.5, -1.0],  0.5),
    ([ 0.0,  0.0, -1.5],  0.0),
]


def run(args):
    os.makedirs(args.outdir, exist_ok=True)
    os.chdir(args.outdir)

    m = 0.6
    R = 0.1
    Tmax = G1_FZ * m
    Ixx = Tmax * R / G1_ROLL
    Iyy = Tmax * R / G1_PITCH
    Izz = Ixx + Iyy
    cm = G1_YAW * Izz / Tmax
    Irotor = G2_YAW * Izz
    k = Tmax / OMEGA_MAX**2

    mc = MultiRotor(Nr=6)
    mc.setInertia(m=m, I=np.diag([Ixx, Iyy, Izz]))
    spin = [-1., +1., -1., +1., -1., +1.]
    for i in range(6):
        psi = -i * np.pi / 3.
        mc.setRotor(i, X=[R*np.cos(psi), R*np.sin(psi), 0.], k=k, cm=spin[i]*cm,
                    wmax=OMEGA_MAX, tau=TAU, kESC=args.kesc, I=Irotor)

    from scipy.spatial.transform import Rotation
    rotBoard = Rotation.from_euler('ZYX', [-120., -90., 0.], degrees=True)
    qx, qy, qz, qw = rotBoard.as_quat()
    MOCKUP_ACC_1G = 256.
    accTrimsBody = np.array([63., -92., 5.]) * 9.81 / MOCKUP_ACC_1G
    accBiasSensor = rotBoard.inv().apply(accTrimsBody)
    rng = np.random.default_rng(args.seed)
    np.random.seed(args.seed)  # IMU noise of PyNDIflight
    imu = IMU(mc, r=np.array([-22., -13., 9.]) * 1e-3, qBody=[qw, qx, qy, qz],
              accBias=accBiasSensor, accStd=0.8, gyroStd=0.08)

    sil = IndiflightSITLWrapper(mc, imu, args.lib, Nr=mc.Nr, Ns=0, escIdle=ESC_IDLE)
    mk = sil.mockup
    mk.load_profile(args.profile)
    for c in args.cli:
        mk.issueCliCommand(c)
    mk.setLogging(True)
    mk.saveConfig()

    # rpm telemetry: noise and delay (in firmware ticks of 1/8 kHz)
    sendOrig = mk.sendMotorSpeeds
    hist = deque([np.zeros(6)] * (args.rpm_delay + 1), maxlen=args.rpm_delay + 1)

    def sendNoisy(omega):
        hist.append(np.asarray(omega, dtype=float) + args.rpm_noise * rng.standard_normal(len(omega)))
        sendOrig(np.maximum(hist[0], 0.))
    mk.sendMotorSpeeds = sendNoisy

    sil.sendMocap()
    mk.sendPositionSetpoint([0., 0., -1.5], 0.)
    mk.enableFlightMode(flightModeFlags.ANGLE_MODE | flightModeFlags.POSITION_MODE | flightModeFlags.LEARNER_MODE)
    mk.enableRxBox(boxId.BOXTHROWTOARM)
    mk.enableRxBox(boxId.BOXARM)

    mc.setPose(x=[0., 0., -0.1], q=[1., 0., 0., 0.])
    mc.setTwist(v=[0., 0., 0.], w=[0., 0., 0.])
    sim = Sim(mc, imu, None, None, sil)
    mc.throw(height=4., wB=[2., -4., 3.], vHorz=[1., -2.], at_time=2.5)

    BAT["fall"] = args.tau_fall_ratio
    dt = 0.000125
    N = int(args.T / dt)
    rec = {k: [] for k in ["t", "x", "vI", "w", "u", "v"]}
    nextWp = 0
    for i in range(N):
        t = sim.t
        if (t >= args.t_steps + nextWp * args.step_s) and (nextWp < args.n_steps):
            pos, yaw = WAYPOINTS[nextWp % len(WAYPOINTS)]
            pos = [args.wp_scale * pos[0], args.wp_scale * pos[1], pos[2]]
            mk.sendPositionSetpoint(pos, args.yaw_scale * yaw)
            nextWp += 1

        BAT["v"] = 1. - args.discharge * t / args.T - args.sag * np.mean(np.clip(mc.r_u, 0., 1.)**1.5)
        sim.tick(dt)

        if not (i % 16):  # 500 Hz
            rec["t"].append(t)
            rec["x"].append(mc.xI.copy())
            rec["vI"].append(mc.vI.copy())
            rec["w"].append(mc.r_w.copy())
            rec["u"].append(mc.r_u.copy())
            rec["v"].append(BAT["v"])

    mk.disarm()
    np.savez(os.path.join(args.outdir, "truth.npz"), **{k: np.array(v) for k, v in rec.items()},
             cli=np.array(args.cli), kESC=args.kesc, tSteps=args.t_steps, stepS=args.step_s, nSteps=args.n_steps,
             waypoints=np.array([w[0] for w in WAYPOINTS]))


if __name__ == "__main__":
    p = ArgumentParser()
    sp = p.add_subparsers(dest="cmd", required=True)
    r = sp.add_parser("run")
    r.add_argument("lib")
    r.add_argument("profile")
    r.add_argument("outdir")
    r.add_argument("--cli", action="append", default=[])
    r.add_argument("--T", type=float, default=30.)
    r.add_argument("--t-steps", type=float, default=8., help="first position step [s]")
    r.add_argument("--step-s", type=float, default=2.5)
    r.add_argument("--n-steps", type=int, default=8)
    r.add_argument("--tau-fall-ratio", type=float, default=1.6)
    r.add_argument("--sag", type=float, default=0.12, help="voltage drop at all motors full, fraction")
    r.add_argument("--discharge", type=float, default=0.10, help="voltage drop over T, fraction")
    r.add_argument("--rpm-noise", type=float, default=30., help="rad/s std")
    r.add_argument("--rpm-delay", type=int, default=2, help="8 kHz ticks")
    r.add_argument("--seed", type=int, default=0)
    r.add_argument("--kesc", type=float, default=K_ESC, help="true ESC nonlinearity, omega ~ sqrt(k u^2 + (1-k) u)")
    r.add_argument("--wp-scale", type=float, default=1., help="scale horizontal waypoint offsets")
    r.add_argument("--yaw-scale", type=float, default=1., help="scale yaw steps")
    args = p.parse_args()
    args.lib = os.path.abspath(args.lib)
    args.profile = os.path.abspath(args.profile)
    args.outdir = os.path.abspath(args.outdir)
    run(args)
