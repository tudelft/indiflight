# Aero model comparison on SIL logs: GlobalPhi, FFAero and aero_id, and the lift direction

2026-11-30. Repo at `e795e3aff` (branch `dev/log-streaming`), with the uncommitted profile change
`learner_mode_fx = 6` in `configs/profiles/DarkO_ThrowToHover.txt` and the changes listed under
"Code changes". The aero_id results are from its default `--wind-mode global` (wind direction and
speed searched globally after the flight) with the accelerometer `accSmooth`, on branch
`aero-id-global-only` (2026-12-01: the cost minimum over wind speed and phi from a 2-D quadratic,
then one exact fit there; `fits_global_b.jsonl`). Earlier
runs are kept: `comparison.txt` (direction search starting at the onboard estimate) and
`comparison_global_accadc.txt` (`accADCafterRpm`); on these SIL logs they differ by at most 0.3 %
on the lift terms.

## Summary

The simulated DarkO (`TailsitterPhi` in `support/simulation/windSpinTailsitterSim.py`) has its
most-efficient lift direction at **ψ = 0°** and **Phi[0,0] = 0.3106**.

| model | log (wind, m/s) | ψ lift | Phi_rot[0,0] | error |
|---|---|---|---|---|
| truth | – | 0.00° | 0.3106 | – |
| tailsitterGlobalPhi | no wind | **−2.51°** | 0.3090 | −0.52 % |
| tailsitterFFAero, global-phi actuation, wind fixed to 0 | no wind | 0.00° | 0.3059 | −1.51 % |
| aero_id, default options (`--wind-mode global`) | no wind | +0.00° | 0.3064 | −1.35 % |
| aero_id, default options | 3.0 from W (`0 3 0`) | −0.02° | 0.3081 | −0.79 % |
| aero_id, default options | 2.83 from NE (`-2 -2 0`) | −0.05° | 0.3080 | −0.83 % |
| tailsitterGlobalPhi, its hardcoded real log `LOG00048_autoId.BFL` (20–90 s) | real flight, indoors | **−2.49°** | 0.1615 | no truth |
| aero_id, `LOG00048_autoId.BFL` (20–90 s, `--wind 0 0`) | real flight, indoors | **−0.58°** | 0.1855 | no truth |

- **Lift direction.** aero_id and FFAero find it within 0.06°. GlobalPhi is the only one that is off,
  by −2.5°, through a cross term Cyu = −0.0121 (4 % of Cxu; the truth is 0). This is not an optimiser
  problem: 100, 300 and 1000 LBFGS epochs give the same loss and the same parameters. Its cause has
  not been investigated.
- **GlobalPhi on its own real log** (`LOG00048_autoId.BFL`, the one hardcoded in
  `tailsitterGlobalPhi.py`) gives almost the same angle, −2.49°, from Cyu = −6.1e-3 and
  Cxu = 0.1612. The angle is nearly identical, while the craft, the data and Cxu (half the sim
  value) all differ. That suggests the GlobalPhi fit itself produces the angle, but a single real log
  cannot show this. There is no truth for that log. Its phi came out at 1.59.
- **Truth** is the `TailsitterPhi` configured in `windSpinTailsitterSim.py` (lines 145–160; mirrored as
  `TRUE_PHI_MATRIX` in `sim_aero_id.py`). That is also what the percentages refer to.
- **Lift after the rotation.** Phi_rot[0,0] is within 2.6 % in every model. The rotation changes it
  by very little (GlobalPhi: +0.17 %, from Cxu 0.3084 to 0.3090), because the cross term is small
  compared with Cxu − Cyv.
- **phi and rate damping.** GlobalPhi's phi is 0.171, about half the true 0.330, and its rate
  terms are the furthest off (Cnp +93 %, Cmq +38 %, Cnr +23 %, Clp −14 %). FFAero inherits part of
  this through GlobalPhi's actuation model (Cnp +55 %, Cmq +10 %). aero_id is within 9 % on all
  rate terms, and within 3 % on all velocity and coupling terms except Cmu in zero wind (−4.4 %).
- **aero_id in zero wind**: the global search finds too little wind to tell a direction and uses
  zero wind. phi comes out at 0.329 and Cxu −1.3 %. (With the onboard estimate as the start, it had
  taken that meaningless direction, "from 119°", at 0.03 m/s and got −2.5 %.)
- **aero_id on the real log** finds the lift direction at −0.6° with `accSmooth`. With
  `accADCafterRpm` it was −1.8°, so most of that offset was aliased motor vibration in the
  accelerometer (logged at 250 Hz without the onboard low-pass). GlobalPhi, which already uses
  `accSmooth`, finds −2.5° there, and also −2.5° in the sim where the truth is 0°.

## Code changes

`tailsitterGlobalPhi.py` fits 14 Phi coefficients. `tailsitter_id/aero_fit.py` (used by
tailsitterFFAero) and aero_id only had 12: they lacked the velocity couplings **Cyu** (Phi 0,1) and
**Czv** (Phi 1,2). Without Cyu, Phi[:2,:2] is diagonal and the eigenvector analysis always gives
ψ = 0. Both terms were added, so all models have the same form:

- `support/LogAnalysis/tailsitter_id/aero_fit.py`: `PHI_NAMES` (14 entries, `Cyu` and `Czv` appended
  after `Cnr`), `PARAM_NAMES = PHI_NAMES + ["Ce_m", "Ce_n"]` and `N_PHI`. The hardcoded indices 12
  and 13 are now `N_PHI`. `PARAM_GROUPS["velocity"]` has the two new terms.
- `support/companion/aero_id/aero_id/model.py`: the same change (`PHI_NAMES`, `N_PHI`, raw columns
  `N_PHI + 3`). Also the output JSON now has `aero.Cyu` and `aero.Czv`.
- `support/companion/aero_id/selftest.py`: the synthetic truth has `Cyu = 5e-3` and `Czv = -3e-3`,
  so the test checks the new terms.
- `support/companion/aero_id/README.md`: mentions the 14 terms. Its 2026-11-29 results table was
  made with the 12-term model.

Checks after the change, both passing:

```sh
python3 support/companion/aero_id/selftest.py
python support/companion/aero_id/test_aero_id.py obj/aero_model_comparison/w0_3_0/logs-mockup/LOG00001.BFL --wind 0 3 0
```

The 12-term aero_id was also run on the same three logs, before the change (kept as
`fits_12term.jsonl`). ψ is 0 by construction there. Its Cxu was −2.5 %, −0.4 % and −0.8 %,
within 0.1 % of the 14-term fit.

New analysis script: `support/LogAnalysis/aeroModelComparison.py`.

## Commands

All from the repo root unless noted. The `obj/` run directories are build output and not tracked.

```sh
# 1. SIL library and bbstream_cli
make TARGET=MOCKUP PROFILE=DarkO_ThrowToHover YES=y -j16
make -C support/companion/bbstream

# 2. Three SIL flights (throw, learner probing, spin both ways, waypoint plan), each streamed through
#    blackbox_serial_packets -> bbstream_cli -> python -m aero_id with default options
#    (--aero-id-args= drops sim_aero_id's default "--update-every 20", which only adds intermediate fits)
#    This first run used the 12-term aero_id; its fits were copied to fits_12term.jsonl.
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --jobs 3 --refly \
    --aero-id-args= --out obj/aero_model_comparison

# 3. After the code change: aero_id again on the same logs (no --refly: the logs are reused)
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --jobs 3 \
    --aero-id-args= --out obj/aero_model_comparison > obj/aero_model_comparison/sim_14term.txt

# 3b. With the four wind modes (later on 2026-11-30): the default --wind-mode global on the same logs
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --jobs 3 \
    --aero-id-args="--wind-mode global" --tag global_b --out obj/aero_model_comparison > obj/aero_model_comparison/sim_global_b.txt

# 4. GlobalPhi + FFAero on the no-wind log, the aero_id fits, the lift direction for all of them
cd support/LogAnalysis
R=../../obj/aero_model_comparison
python aeroModelComparison.py --nowind-dir $R/w0_0_0 --aero-id-dirs $R/w0_0_0 $R/w0_3_0 $R/wm2_m2_0 \
    --fits fits_global_b.jsonl --json $R/comparison_global_b.json > $R/comparison_global_b.txt
# (3b and 4 were repeated on 2026-12-01 on branch aero-id-global-only; the tables show that run)

# 5. Cross-check: the tailsitterFFAero CLI on the same span gives the identical fit to step 4
L=$R/w0_0_0/logs-mockup/LOG00001.BFL
MPLBACKEND=Agg python tailsitterFFAero.py --file $L --logId 1 --resetTime --crop 4.88 111.572 --fit-phi \
    --no-show --no-flight-plots global-phi --source-file $L --source-logId 1 --source-resetTime \
    --source-crop 4.88 111.572
```

### What each model is, exactly

- **Span.** GlobalPhi and FFAero use t = 4.880 s to 111.572 s of the no-wind log. That is from 0.5 s
  after the throw to the end of WAYPOINT_MODE, taken from `fc_phase` in `flight_span()`. aero_id
  uses the same phases (launch, probing, recovery, spin and waypoints) with its 0.5 s warmup, so the
  data are nearly the same.
- **GlobalPhi:** `tailsitter_id.global_phi.fit_global_phi(src, epochs=100, use_acc_smooth=True)`.
  This is the library port of `tailsitterGlobalPhi.py`, with the same model, preprocessing (10 Hz
  causal filter plus 50 Hz on everything except accSmooth, localVel and localQuat), exclusions
  (`czd2`, `cndd`, `cmww`), loss weights and 100 LBFGS epochs. The only difference is that
  `ROTATE_XY_TARGETS` is off: the script has it on with a random angle, which would rotate ψ.
  The script itself has a hardcoded log path, so it was not run directly.
- **FFAero:** the global-phi path of `tailsitterFFAero.py`. The actuation model is GlobalPhi
  without its aero part, fitted on the same log and span. The target uses the CLI defaults (5 Hz
  causal filter, `vel`, `accADCafterRpm`). The wind is fixed to 0 (`--wind` default, no
  `--fit-wind`), and phi is fitted (`--fit-phi`, Powell from 0), so that all models have a
  fitted phi.
- **aero_id:** `python -m aero_id --csv - --params params.csv --out fits.jsonl`. All options are at
  their defaults: phases launch, probing, recovery, spin and waypoints; `--wind-speeds 0:8:0.5`;
  `--phi-grid 0:0.8:0.2`; `--refine 2`; `--d0 auto`; `--filter-hz 10` (after the firmware PT2 at
  `acc_lpf_hz` on all channels but `accSmooth`); `--wind-mode global`
  (direction searched every 30°, then refined, and the wind speed, on all fit phases). The last
  `final` record of `fits_global_b.jsonl` is used.

### GlobalPhi on its hardcoded real log

`tailsitterGlobalPhi.py` itself fits `/home/tmblaha/Downloads/LOG00048_autoId.BFL` with
`resetTime=True, timeRange=(20000, 90000)`. The run above replaced that log with the SIL log.
For comparison, the same fit on the original log, with the script's settings (`USE_ACC_SMOOTH`,
`servo1_sign=1`, the same exclusions, 100 epochs) except `ROTATE_XY_TARGETS = False`, run from
`support/LogAnalysis`:

```python
from indiflight_log_tools import IndiflightLog
from tailsitter_id import global_phi as gp
from aeroModelComparison import lift_direction
log = IndiflightLog("/home/tmblaha/Downloads/LOG00048_autoId.BFL", resetTime=True, timeRange=(20000, 90000))
prep = gp.prepare_data(log.data, use_acc_smooth=True, servo1_sign=1, xy_rotation=None)
model = gp.fit(prep['x'], prep['y_true'], prep['n_samples'], exclude=['czd2', 'cndd', 'cmww'], epochs=100, lr=5e-1)
print(lift_direction(gp.phi_matrix(model)))
```

| | Cxu | Cyu | Cyv | Czu | Czv | Czw | Clv | Clp | Cmu | Cmw | Cmq | Cnv | Cnp | Cnr |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| LOG00048 | +1.612e-01 | −6.079e-03 | +2.156e-02 | +2.144e-02 | −1.617e-04 | +2.525e-02 | +1.256e-03 | +1.233e-03 | +2.154e-04 | +7.737e-05 | −4.528e-06 | −4.737e-04 | +7.348e-05 | +5.121e-04 |

- phi = 1.586.
- d0 = −0.366, −0.447.
- ψ = −2.49°.
- Eigenvalues of Phi[:2,:2] are 0.16145 and 0.02129, so Phi_rot[0,0] = 0.16145.

### aero_id on LOG00048 (indoors: `--wind 0 0`)

The log is from firmware without `fc_phase`, so aero_id cannot tell the phases apart: every airborne
sample is "launch". `--crop` gives it GlobalPhi's span. aero_id uses `accSmooth` (2026-12-01), as
GlobalPhi does.

```sh
cd support/companion/aero_id
L=/home/tmblaha/Downloads/LOG00048_autoId.BFL; R=../../../obj/aero_model_comparison
python -m aero_id --log $L --wind 0 0 --crop 20 90 --out $R/log48_v4_crop.jsonl
python -m aero_id --log $L --wind 0 0 --out $R/log48_v4_full.jsonl
python -m aero_id --log $L --wind 0 0 --crop 20 90 --phi-grid 0:3:0.2 --out $R/log48_v4_crop_phi3.jsonl
cd ../../LogAnalysis
python aeroModelComparison.py --real-log $L --real-crop 20 90 --real-aero-id "aero_id 20-90 s=$R/log48_v4_crop.jsonl" \
    "aero_id whole log=$R/log48_v4_full.jsonl" "aero_id 20-90 s, --phi-grid 0:3:0.2=$R/log48_v4_crop_phi3.jsonl"
```

| | GlobalPhi script (20-90 s) | aero_id 20-90 s | aero_id whole log | aero_id 20-90 s, --phi-grid 0:3:0.2 |
|---|---|---|---|---|
| wind used (N, E) | +0.00, +0.00 | 0 (ground speed) | 0 (ground speed) | 0 (ground speed) |
| phi | 1.586 | 0.863 | 0.863 | 1.683 |
| d0 | -0.366, -0.447 | -0.765, -0.248 | -0.709, -0.257 | -0.792, -0.231 |
| Cxu Phi[0,0] | +1.6119e-01 | +1.8548e-01 | +1.8750e-01 | +1.7544e-01 |
| Cyu Phi[1,0] | -6.0786e-03 | -1.6239e-03 | -1.7026e-03 | -1.6749e-03 |
| Cyv Phi[1,1] | +2.1556e-02 | +2.6052e-02 | +2.6223e-02 | +2.4776e-02 |
| Czu Phi[2,0] | +2.1444e-02 | +2.2103e-02 | +2.2008e-02 | +2.0957e-02 |
| Czv Phi[2,1] | -1.6173e-04 | -2.4662e-03 | -2.4508e-03 | -2.0355e-03 |
| Czw Phi[2,2] | +2.5248e-02 | +3.3003e-02 | +3.3264e-02 | +3.1552e-02 |
| Clv Phi[3,1] | +1.2563e-03 | +2.0358e-03 | +1.8521e-03 | +1.7716e-03 |
| Clp Phi[3,3] | +1.2327e-03 | +2.5783e-03 | +2.0859e-03 | +1.9029e-03 |
| Cmu Phi[4,0] | +2.1542e-04 | -6.0792e-05 | -4.2774e-05 | -9.8285e-06 |
| Cmw Phi[4,2] | +7.7367e-05 | +9.5107e-05 | +1.4163e-04 | +1.0704e-04 |
| Cmq Phi[4,4] | -4.5282e-06 | +6.8575e-04 | +6.3836e-04 | +4.8145e-04 |
| Cnv Phi[5,1] | -4.7372e-04 | -3.6286e-04 | -4.4586e-04 | -3.9538e-04 |
| Cnp Phi[5,3] | +7.3482e-05 | +8.2469e-04 | +6.5250e-04 | +6.2644e-04 |
| Cnr Phi[5,5] | +5.1208e-04 | +5.6928e-04 | +7.5759e-04 | +5.8634e-04 |
| **ψ lift (deg)** | **-2.49** | **-0.58** | **-0.60** | **-0.64** |
| eig Phi[:2,:2] | 1.6145e-01, 2.1292e-02 | 1.8550e-01, 2.6035e-02 | 1.8751e-01, 2.6205e-02 | 1.7546e-01, 2.4758e-02 |
| **Phi_rot[0,0]** | **+1.6145e-01** | **+1.8550e-01** | **+1.8751e-01** | **+1.7546e-01** |
| Phi_rot[0,1] (should be 0) | +3.2e-19 | +2.0e-19 | -6.0e-19 | -5.6e-19 |

- **`accSmooth` vs `accADCafterRpm`** (the earlier run, `comparison_log48.txt`):
  - R² of the forces 0.36 / 0.37 / 0.41 → 0.87 / 0.90 / 0.975 (moments unchanged at about 0.3: the
    gyro is the same);
  - lift direction −1.8° → −0.6°;
  - std of Cxu and Czu 3 to 6 times smaller;
  - phi becomes identifiable: with the wider grid 1.68 ± 0.04 (before the cost was flat up to 3),
    near GlobalPhi's 1.59. The default grid (0 to 0.8) is too narrow for this craft: phi ends at its
    edge (0.863), and Cxu trades off against it (0.185 at 0.86, 0.175 at 1.68; GlobalPhi 0.161).
- **d0 still differs from GlobalPhi's** (−0.77 / −0.25 against −0.37 / −0.45). aero_id fits each
  rotor's pitch effectiveness separately; on this log they come out 1.8 times apart, GlobalPhi shares
  one (`cmd`). See "How d0 is found" in the aero_id README.

### tailsitterGlobalPhi.py itself (ROTATE_XY_TARGETS = False)

With the de-rotation test switched off in the script (`ROTATE_XY_TARGETS = False`,
`RANDOMIZE_ROTATION = False`), the script was run unmodified on its hardcoded log. For the SIL log,
a scratch copy changed only the `log =` line:

```sh
cd support/LogAnalysis
R=/mnt/data/Work/Tools/indiflight/obj/aero_model_comparison
export QT_QPA_PLATFORM=offscreen PYTHONPATH=$PWD
python tailsitterGlobalPhi.py > $R/globalphi_script_LOG00048.txt
sed 's|^log = IndiflightLog(.*|log = IndiflightLog("'$R'/w0_0_0/logs-mockup/LOG00001.BFL", resetTime=True, timeRange=(4880, 111572))   # SIL, no wind|' \
    tailsitterGlobalPhi.py > /tmp/tailsitterGlobalPhi_sim.py
python /tmp/tailsitterGlobalPhi_sim.py > $R/globalphi_script_sim.txt
```

| log | phi | Cxu | Cyu | psi | Phi_rot[0,0] |
|---|---|---|---|---|---|
| SIL no wind, t 4.88 to 111.572 s | 0.169 | +3.086e-01 | −1.218e-02 | **−2.523°** | +3.091e-01 (−0.48 %) |
| LOG00048_autoId, t 20 to 90 s | 1.586 | +1.612e-01 | −6.079e-03 | **−2.488°** | +1.615e-01 |

- **LOG00048:** identical to the library run above.
- **SIL log:** within 0.02° and 0.1 % of the library run. The small difference comes from the
  cropping: `IndiflightLog(timeRange=...)` here, `load_log(crop=...)` there.
- **Simulator verification fails on both logs.** With the rotation off, the script's pyIndiflight
  check at the end runs again, and every case except `off` fails:
  - SIL log: error norms 0.002 to 0.05, and `throw` 31.
  - LOG00048: error norms 0.04 to 0.4, and `throw` 17.

  The cause was not investigated.

### Lift-direction code

From `tailsitterGlobalPhi.py:186-200`, unchanged, in `aeroModelComparison.lift_direction()`:

```python
lam, V = np.linalg.eigh(PHI[:2, :2])
V = V[:, ::-1]                      # order by descending eigenvalue, x-like axis first
if V[0, 0] < 0: V[:, 0] *= -1       # make the first axis point along +x-ish ...
V[:, 1] = np.array([-V[1, 0], V[0, 0]])  # ... and the second 90 deg ccw, so det(R) = +1
psi = np.arctan2(V[1, 0], V[0, 0])  # rotation angle of the new axes w.r.t. the old ones (about z)

Rz = np.eye(3)
Rz[:2, :2] = V
R6 = np.kron(np.eye(2), Rz)         # velocities and body rates rotate identically
PHI_rot = R6.T @ PHI @ R6           # coefficients expressed in the rotated frame
```

The GlobalPhi convergence check (scratch script, run from `support/LogAnalysis`):

```python
from aeroModelComparison import flight_span, lift_direction
from tailsitter_id.data import load_log
from tailsitter_id import global_phi
f = "../../obj/aero_model_comparison/w0_0_0/logs-mockup/LOG00001.BFL"
log, _ = load_log(f, reset_time=True); span = flight_span(log.data)
_, src = load_log(f, reset_time=True, crop=span)
prep = global_phi.prepare_data(src, use_acc_smooth=True)
for ep in (100, 300, 1000):
    m = global_phi.fit(prep['x'], prep['y_true'], prep['n_samples'], epochs=ep, verbose=False)
    print(ep, lift_direction(global_phi.phi_matrix(m)))
# all three: loss 0.009209, phi 0.171, Cyu -1.213e-02, psi -2.51 deg, Phi_rot[0,0] 0.30898
```

## Full results

Phi in force/moment units (N per (m/s)², TailsitterPhi convention). Percentages are relative to the
truth. Cyu and Czv are 0 in the truth.

| | truth | GlobalPhi (0 wind) | FFAero/global-phi (0 wind) | aero_id, wind 0,0 m/s | aero_id, wind 0,3 m/s | aero_id, wind -2,-2 m/s |
|---|---|---|---|---|---|---|
| wind used (N, E) | – | +0.00, +0.00 | +0.00, +0.00 | 0 (ground speed) | -0.01, +3.00 | -2.00, -2.00 |
| phi | 0.330 | 0.171 | 0.293 | 0.329 | 0.312 | 0.309 |
| d0 | -0.362, -0.154 | -0.361, -0.155 | -0.361, -0.155 | -0.357, -0.159 | -0.359, -0.157 | -0.366, -0.150 |
| Cxu Phi[0,0] | +3.1060e-01 | +3.0845e-01 (-0.7 %) | +3.0590e-01 (-1.5 %) | +3.0641e-01 (-1.3 %) | +3.0814e-01 (-0.8 %) | +3.0802e-01 (-0.8 %) |
| Cyu Phi[1,0] | +0.0000e+00 | -1.2127e-02 | +1.9024e-05 | +3.5282e-06 | -9.8912e-05 | -2.2751e-04 |
| Cyv Phi[1,1] | +3.6030e-02 | +3.2754e-02 (-9.1 %) | +3.4223e-02 (-5.0 %) | +3.6335e-02 (+0.8 %) | +3.7010e-02 (+2.7 %) | +3.6912e-02 (+2.4 %) |
| Czu Phi[2,0] | +4.1480e-02 | +4.3685e-02 (+5.3 %) | +4.0773e-02 (-1.7 %) | +4.0668e-02 (-2.0 %) | +4.0755e-02 (-1.7 %) | +4.0706e-02 (-1.9 %) |
| Czv Phi[2,1] | +0.0000e+00 | -5.3113e-04 | +1.0720e-03 | -5.1133e-05 | +5.7808e-06 | +6.9796e-07 |
| Czw Phi[2,2] | +4.4650e-02 | +4.7055e-02 (+5.4 %) | +4.4406e-02 (-0.5 %) | +4.4209e-02 (-1.0 %) | +4.4941e-02 (+0.7 %) | +4.4795e-02 (+0.3 %) |
| Clv Phi[3,1] | +1.3550e-03 | +1.2085e-03 (-10.8 %) | +1.4164e-03 (+4.5 %) | +1.3014e-03 (-4.0 %) | +1.3358e-03 (-1.4 %) | +1.3510e-03 (-0.3 %) |
| Clp Phi[3,3] | +8.2900e-04 | +7.1635e-04 (-13.6 %) | +7.9878e-04 (-3.6 %) | +7.8297e-04 (-5.6 %) | +8.1408e-04 (-1.8 %) | +7.9318e-04 (-4.3 %) |
| Cmu Phi[4,0] | -1.6130e-04 | -2.1345e-04 (+32.3 %) | -1.8296e-04 (+13.4 %) | -1.5808e-04 (-2.0 %) | -1.6103e-04 (-0.2 %) | -1.6035e-04 (-0.6 %) |
| Cmw Phi[4,2] | +1.9510e-04 | +2.0424e-04 (+4.7 %) | +2.0651e-04 (+5.9 %) | +1.9313e-04 (-1.0 %) | +1.9804e-04 (+1.5 %) | +1.9770e-04 (+1.3 %) |
| Cmq Phi[4,4] | +4.0930e-04 | +5.6347e-04 (+37.7 %) | +4.4966e-04 (+9.9 %) | +3.8214e-04 (-6.6 %) | +3.9395e-04 (-3.8 %) | +3.9890e-04 (-2.5 %) |
| Cnv Phi[5,1] | -3.5380e-03 | -3.5025e-03 (-1.0 %) | -3.3043e-03 (-6.6 %) | -3.4750e-03 (-1.8 %) | -3.5280e-03 (-0.3 %) | -3.5417e-03 (+0.1 %) |
| Cnp Phi[5,3] | +7.4940e-04 | +1.4492e-03 (+93.4 %) | +1.1604e-03 (+54.8 %) | +7.7734e-04 (+3.7 %) | +8.0505e-04 (+7.4 %) | +7.8548e-04 (+4.8 %) |
| Cnr Phi[5,5] | +2.7900e-03 | +3.4269e-03 (+22.8 %) | +2.5603e-03 (-8.2 %) | +2.5680e-03 (-8.0 %) | +2.6518e-03 (-5.0 %) | +2.6469e-03 (-5.1 %) |
| **ψ lift (deg)** | **+0.00** | **-2.51** | **+0.00** | **+0.00** | **-0.02** | **-0.05** |
| eig Phi[:2,:2] | 3.1060e-01, 3.6030e-02 | 3.0898e-01, 3.2221e-02 | 3.0590e-01, 3.4223e-02 | 3.0641e-01, 3.6335e-02 | 3.0814e-01, 3.7010e-02 | 3.0802e-01, 3.6912e-02 |
| **Phi_rot[0,0]** | **+3.1060e-01** | **+3.0898e-01** (-0.52 %) | **+3.0590e-01** (-1.51 %) | **+3.0641e-01** (-1.35 %) | **+3.0814e-01** (-0.79 %) | **+3.0802e-01** (-0.83 %) |
| Phi_rot[0,1] (should be 0) | +0.0e+00 | -2.0e-21 | -1.3e-21 | +1.5e-23 | -6.5e-21 | +8.7e-21 |

Other outputs (from `comparison_global_b.txt` and the `sim_global_b.txt` report):

- **d0** (true −0.362, −0.154): GlobalPhi −0.361, −0.155 (FFAero uses it too). aero_id: −0.357,
  −0.159 / −0.359, −0.157 / −0.366, −0.150.
- **aero_id wind** (true 0 / 3.000 / 2.828 m/s): 0 (too little to tell a direction) / 2.998 /
  2.826 m/s, direction error 0.2° and 0.1°.
- **R²:**
  - aero_id: forces 0.996 to 1.000, moments 0.96 to 0.99.
  - FFAero, against the GlobalPhi actuation residual: Fx 0.992, Fy 0.985, Fz 0.967, Mx 0.742,
    My 0.733, Mz 0.981.
- **Positive definiteness:** FFAero's Phi is not positive definite (smallest eigenvalue −8e-6),
  through Czv = 1.07e-3 and Cnp. The truth's Czv is 0.
- **Samples used by aero_id:** 26,287 (no wind), 32,000 (from W), 31,536 (from NE). The no-wind
  flight's waypoint plan finished sooner: 66 s, against 89 s with wind from W (`console.txt`).

## Limitations

- These are single runs, with one seed per flight.
- The simulated craft has exactly the model structure being fitted, and its wind is constant. On a
  real craft, unmodelled aerodynamics and gusts add errors that these numbers do not show (see the
  aero_id README).
- GlobalPhi and FFAero were run only on the no-wind log, as asked. They assume zero wind.
