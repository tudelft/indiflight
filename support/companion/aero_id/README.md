# aero_id: tailsitter model from the live blackbox stream

Fits the full tailsitter model on the companion (Raspberry Pi Zero 2 W) while the craft flies: actuation, body aerodynamics (phi theory) and elevon freestream effectiveness. Input is the CSV that `bbstream_cli` writes to a pipe. Pure Python and numpy; the Pi needs `python3-numpy`.

The model has the structure of `tailsitterGlobalPhi.py` (`support/LogAnalysis/tailsitter_id/global_phi.py`): forces, moments and aerodynamics are fitted together. Besides the model, it estimates the wind (direction and speed), in one of four modes.

Why not the `rls` path of `tailsitterFFAero.py` (`offline_rls`, then `aero_fit` on its residual)? That path fits moments only and has no elevon rate terms. It was implemented here first and removed again. On the same 3 m/s SIL log it gave Cmq at +150 %, against −7 % here. Dropping only the servo rate and acceleration terms from this model gives +126 %, so the difference is the model structure, not the wind.

## The model and the fit

`tailsitterGlobalPhi.py` fits with LBFGS, but its model is nonlinear only in phi (inside eta), the elevon zero angles d0 and the wind. For fixed values of these three, everything else is one linear weighted least squares problem. aero_id solves it from Gram matrices of the regressors per flight phase, so it needs no samples for that part. Any choice of phases is a sum of matrices.

- **Actuation**, in force and moment units, with mass and inertia known (target `I Odot + O × I O`). It is the linear superset of GlobalPhi's terms:
  - `w²` and `w² d` per rotor and output. This absorbs d0, and GlobalPhi's sum and difference structure.
  - Servo rate and acceleration (GlobalPhi's `cxdd`, `cydd`, `cmdd`, `cmddd`, `cndd`).
  - Rotor acceleration (`cnwd`) and the rotor gyroscopic terms.
  - The IMU offset from the CG.
- **Aero**: the 14 Phi coefficients of GlobalPhi (since 2026-11-30 including the velocity couplings `Cyu` (Phi 0,1) and `Czv` (Phi 1,2), so that the lift direction can be found from the eigenvectors of Phi[:2,:2]), plus `Ce_m` and `Ce_n` of `tailsitter_id/aero_fit.py`. The airspeed is `v − wind`, with the inertial velocity `vel` from the log.
- **d0** only enters the elevon freestream terms. Their regressor is stored in two parts, so d0 is chosen at solve time. The default `auto` takes it from the pitch actuation (see "How d0 is found" below).

### How d0 is found

d0 is the elevon angle at which rotor m's slipstream over its elevon makes no pitch moment.

- **Pitch row.** The actuation terms of the pitch row My are, per rotor m:

  `My = k_m w_m² + kd_m w_m² d_m + (servo rate and acceleration, rotor acceleration and gyroscopic terms)`

  This is GlobalPhi's `cmd · w_m² (d_m − d0_m)` multiplied out. aero_id only keeps it linear.
- **Formula.** Setting the w_m² part to zero at d_m = d0_m gives `d0_m = −k_m / kd_m`. That assumes thrust alone makes no pitch moment, which is GlobalPhi's default exclusion of `cmww`. If it does (CG off the thrust line), d0 becomes the angle that trims that moment.
- **Iteration.** k_m and kd_m come from the same weighted least squares as everything else. d0 is then put into the elevon freestream terms (`Ce_m`, `Ce_n`), and the solve is iterated 3 times.
- **Data.** It uses every sample of the selected phases, not only the probing. It needs the elevons to move independently of w², and pitch control in any flight does that. On the SIL it is within 0.01 rad from the waypoints alone, with or without probing (2026-11-30).
- **Real logs.** Each rotor gets its own kd_m. If the two rotors are hard to tell apart (w_0² ≈ w_1², elevons moving together), the ratio is poorly determined. On LOG00048 (real flight indoors, no probing, `--wind 0 0`), aero_id's two pitch effectivenesses kd came out 1.8 times apart and d0 at −0.71 / −0.25 (whole log; −0.77 / −0.25 for 20 to 90 s). GlobalPhi, whose `cmd` is shared by both rotors, gives −0.37 / −0.45 there.
## How it works, step by step

The same steps 1 to 3 run in every mode. Steps 4 and 5 depend on the wind mode (`--wind-mode`, or `--wind N E` for `fixed`):

| mode | wind direction | wind speed | phi | during the flight (step 4) | at the fit (step 5) |
|---|---|---|---|---|---|
| `onboard` | `--wind-dir`, else the onboard estimator, locked when the waypoints start | grid along it, interpolated | grid, interpolated | Gram matrices on the speed × phi grid, accumulated live | one batched solve on the grid: about 0.01 s |
| `global` (default) | searched globally, all fit phases | grid + refinement, all fit phases | grid + refinement, all fit phases | samples into the buffer | everything from the buffer: 2 to 6.5 s (PC) |
| `spin` | searched globally, spin phase only | grid + refinement, spin phase only | grid + refinement, all fit phases | samples into the buffer | from the buffer: 1.3 to 2.3 s |
| `fixed` | given | given | grid + refinement, all fit phases | samples into the buffer | from the buffer: 0.2 to 0.4 s |

### 1. Data ingress

1. **Source.** `bbstream_cli`'s CSV on stdin (`--csv -`, on the companion), or a `.BFL` replayed with indiflight_log_tools (`--log`, on a PC; `--crop START END` cuts it). Only the columns aero_id needs are parsed (`units.needed_columns()`): `time`, `gyroADCafterRpm`, `accSmooth`, `omegaUnfiltered`, `servo_feedback`, `quat`, `vel`, `motor`, `pos[2]`, `fc_phase`, `tt_active`, `wind_dir`, `wind_state`.
2. **Header values.** `acc_1G`, `blackbox_high_resolution`, `motorOutput` and `acc_lpf_hz` are not in the rows. They come from the CSV that `bbstream_cli -H` writes (`--params`), or from the log's header, or else from `--acc-1g`, `--high-res`, `--acc-lpf-hz`.
3. **Blocks.** Rows arrive in blocks of `--batch` (64) and are converted to SI (`units.to_si()`). When the time goes backwards (a new log after re-arming), everything starts again.

### 2. Filtering

1. **Sample rate** from the time column (250 Hz in the logs here).
2. **Firmware PT2 on all channels but the accelerometer.** `accSmooth` is the accelerometer after the onboard PT2 at `acc_lpf_hz` (50 Hz), applied before the blackbox decimates to 250 Hz, so motor vibration does not alias into the band of the fit. The 15 other channels (gyro 3, rotor speeds 2, servo angles 2, quaternion 4, velocity 3) get the same PT2 here (`filters.pt2_gain()`, the formula of `pt2FilterGain()`). A discrete PT1 delays slow signals by its RC at any sample rate, so all channels end up with the same lag.
3. **Low-pass.** Then one causal 2nd order Butterworth on all 17 channels (`--filter-hz`, 10 Hz as GlobalPhi).
4. **Derivatives.** Backward differences of the filtered signals: body rate derivative, rotor acceleration, servo rate and servo acceleration.
5. **Gaps.** A gap over 50 ms restarts the filters, and `--warmup` (0.5 s) is skipped after the start and after every gap.

### 3. Phases, selection and the trigger

1. **Labels.** Each sample gets a phase from `fc_phase` and `tt_active` (`phases.PhaseTracker`, see "Phases" below), or is left out (disarmed, idle hold before the throw, motors off, on the ground, warmup).
2. **Final fit** at the falling edge of WAYPOINT_MODE; if there is none, at disarm or at the end of the stream.
3. **Updates.** With `--update-every S`, also every S seconds during the waypoints.

### 4. Pre-computing, during the flight

- **`onboard`:**
  1. Until the wind direction is known, the labelled samples go into the buffer. With `--wind-dir` it is known from the start. Otherwise it is the latest valid onboard estimate (`wind_dir`, `wind_state`) when the first waypoints sample arrives, or at a fit before that.
  2. At that moment, the Gram matrices are computed from the buffer once for every grid point (`--wind-speeds` × `--phi-grid`, 17 × 5 = 85 points), per output row and per phase (`model.Statistics`), and the buffer is dropped.
  3. From then on, every block is added to these Gram matrices as it arrives.
- **`global`, `spin`, `fixed`:** the labelled, filtered samples are appended to the buffer (float32, about 50 kB per second of flight). Nothing else is computed.

### 5. Solving, at the fit

**The linear core** is the same in every mode. For one wind vector and one phi, the model is linear in all other parameters (see "The model and the fit"). The Gram matrices of its regressors give the normal equations of a weighted least squares problem.
- **Row weights:** 1/RMS of each output's residual. The first pass uses 1/std of the output, and the weights are then held fixed, so that the costs of different grid points and directions are comparable.
- **d0:** `auto` takes it from the pitch actuation, iterated 3 times.
- **Batching:** all grid points are solved in one batched solve.

No simplex or gradient method is used: everything is grids and 1-D parabolas.

- **`onboard`:**
  1. Solve all grid points; the best one has the least weighted residual.
  2. A parabola per axis through it and its neighbours gives the wind speed and phi between the grid points.
  3. The Gram matrices at that point are interpolated (Lagrange, 3 × 3 points) and solved.
  4. There is no refinement, because that would need the samples again. The interpolation costs 2 to 4 % on the lift terms; a finer grid reduces that.
- **`global`:**
  1. **Direction.** The cost of a direction is the least weighted residual over a coarse speed grid (1 m/s steps, phi fixed at the middle of its grid). The Gram matrices for it are computed from the buffer.
     - It is evaluated every 30°.
     - Around the best one, parabola steps through ψ−h, ψ, ψ+h follow, with h = 4° and then 1.5°, each repeated while the vertex lies beyond the bracket, at most 30° from the best. That is 20 to 40 evaluations.
     - If the best speed is below 0.5 m/s, there is no direction to find, and the wind is zero.
  2. **Wind speed and phi.** Gram matrices from the buffer on the full speed × phi grid along that direction, then solved as in `onboard` 1 to 3.
  3. **Refinement** (`--refine 2`). Each level computes exact Gram matrices from the buffer on a 3 × 3 grid around the estimate, with a 4 times finer step (0.125 m/s and 0.05, then 0.03 m/s and 0.0125), and solves again.
- **`spin`:** `global` steps 1 to 3 on the spin samples only (all fit phases if there was no spin), which gives the wind direction and speed. Then, with that wind fixed, phi on its grid with refinement, on all fit phases.
- **`fixed`:** with the given wind, phi on its grid with refinement, on all fit phases.

## Running

```sh
# companion (deployed build directory): UART -> bbstream_cli -> aero_id
./live.sh -d /dev/serial0 -b 2000000 -o ~/aero_id_logs
# the same by hand
bbstream_cli -d /dev/serial0 -b 2000000 -o /dev/stdout -H params.csv \
  | ./aero_id.sh --csv - --params params.csv --out fits.jsonl

# PC: replay a log (needs indiflight_log_tools); run from this directory or put it on PYTHONPATH
python -m aero_id --log LOG00001.BFL                        # --wind-mode global
python -m aero_id --log LOG00001.BFL --wind-mode spin
python -m aero_id --log LOG00001.BFL --wind-mode onboard --update-every 20
python -m aero_id --log LOG00001.BFL --wind 0 3               # wind fixed (tests; 0 0 indoors)
python -m aero_id --log LOG00048_autoId.BFL --crop 20 90      # a log without fc_phase: crop by hand
```

- **Header values.** `acc_1G`, `blackbox_high_resolution` and `motorOutput` are not in the CSV. When streaming, they come from the CSV that `bbstream_cli -H` writes (`--params`, rewritten for every header). With `--log` they come from the log's own header. Without either, give `--acc-1g` and `--high-res`.
- **Output.** Every fit is one JSON line. It holds:
  - the parameters with names and std, Phi, phi and d0;
  - the wind speed and direction, where they came from, and the onboard estimate for comparison;
  - R² per output, the cost over the grid, and the sample counts per phase.

  The summary on stderr prints the lift terms Cxu (Phi 0,0) and Czu (Phi 2,0) first.
- **When it fits.**
  - The final fit runs at the falling edge of WAYPOINT_MODE (the `fc_phase` flag): the plan is finished, so the firmware switched the mode off and holds the last waypoint in position mode (`updateWaypointMode()`), or the pilot switched it off earlier (position mode arrests the motion). The pilot then turns the switch off; the mode stays off until the switch is cycled.
  - Before that, it fits every `--update-every` s during the waypoints. Cheap in `onboard`; in the other modes every update is a full fit from the buffer.
  - Without a trigger, it fits at disarm or at the end of the stream.

| option | default | |
|---|---|---|
| `--phases` | all but `other` | phases used, comma separated, or `all` |
| `--wind-mode` | `global` | `onboard`, `global` or `spin`, see above |
| `--wind-dir N E D` | onboard estimate | `--wind-mode onboard` only: the direction (the air moves to) |
| `--wind N E` | estimated | fixes the wind, no estimation (tests; `0 0` indoors) |
| `--min-height` | 0.3 m | without a throw: ground check above the arming point, 0 = off |
| `--crop START END` | | with `--log`: only that span (s from the first sample) |
| `--wind-speeds`, `--phi-grid` | `0:8:0.5`, `0:0.8:0.2` | grids, `a:b:step` or `v1,v2,...`; one value fixes it |
| `--refine` | 2 | levels of exact local grids from the buffer (not in `onboard`) |
| `--d0` | `auto` | or two angles in rad |
| `--filter-hz` | 10 | low-pass of all signals |

**Phases** come from the `fc_phase` log field (`blackbox.c`, `blackboxFcPhase()`) and `tt_active`:

- `launch`: from the throw (state THROWN) to the probing. Without a throw (a takeoff flown by hand), it lasts from arming to the waypoints.
- `probing`: the learner query, states DELAY and ACTIVE.
- `recovery`: from the end of the probing to spin mode.
- `spin`: trajectory tracker spin mode.
- `waypoints`: WAYPOINT_MODE, the flag, so the firmware's auto-off at the end of the plan shows.
- `other`: hover between and after these.

Some samples are left out:
- while disarmed, while the throw holds idle, and before the throw is complete;
- without a throw, less than `--min-height` (0.3 m) above the arming point, which means on the ground.
  - The arming point is `pos[2]` at the first armed sample, if the craft rests there (below 0.3 m/s). The blackbox log starts at arming.
  - If the stream starts while the craft moves, or has no `pos[2]`, nothing is left out.
- with all motors off;
- for `--warmup` s after the start and after every gap in the stream.

## Deploying to the companion

Same container as `../bbstream` (see its README). From the repo root, with `remote.env` filled in:

```sh
docker run -v rootfs:/rootfs --mount type=bind,src=./,dst=/package --env-file=./remote.env \
  aarch64-linux-gnu-cross --processes=8 --clean-build --deploy=/home/pi --wd=support/companion/aero_id
```

- Nothing is compiled. `CMakeLists.txt` copies the package, `selftest.py`, `aero_id.sh` and `live.sh` into `build-aarch64-linux-gnu/`, which ends up in `~/aero_id/build-aarch64-linux-gnu/` on the Pi.
- `live.sh` finds the deployed bbstream at `~/bbstream/build-aarch64-linux-gnu/bbstream_cli`, or `$BBSTREAM_CLI`.
- On the Pi: `sudo apt install python3-numpy`, then `cd ~/aero_id/build-aarch64-linux-gnu && python3 selftest.py`.
- Native: `mkdir build && cd build && cmake .. && make && make test`.

## Resources

Measured on a PC, with the SIL flights above (70 to 110 s at 250 Hz), through `bbstream_cli -f` and a pipe:

- **While streaming:** filtering (PT2 and Butterworth, 17 channels), phases and the buffer, about 2 % of one core in real time; in `onboard` also the live statistics. The buffer is about 50 kB per second of flight.
- **The final fit:** `onboard` 0.01 to 0.03 s; `fixed` 0.2 to 0.4 s; `spin` 1.2 to 2.1 s (direction and speed from the 7,500 spin samples); `global` 2 to 7 s (direction search over all 20,000 to 32,000 samples, 20 to 40 evaluations).
- **On the Pi:** a Cortex-A53 at 1 GHz is perhaps 5 to 10 times slower: `global` would take 10 s to about a minute after the waypoints end. Not measured yet: `selftest.py` prints the numbers. If it is too slow, the direction search's coarse speed grid and the number of headings are the knobs.
- **BLAS threads:** aero_id limits BLAS to one thread (`aero_id/__init__.py`). Otherwise OpenBLAS spun up 9 threads for these small matrices, used 10 times the CPU, and would take cores from the UART reader.

## Tests

- **`selftest.py`** needs only numpy, so it also runs on the Pi.
  - On synthetic samples made with the model (regressors written out independently), `global` recovers the wind direction and speed, phi, d0 and Phi; with the exact wind also the actuation. (Noise free, the cost near the optimum is cancellation noise of the Gram matrices, so the joint grid stops at phi 0.324 instead of 0.330, which moves weakly excited servo rate terms by up to 15 %.)
  - `spin` finds the wind from the spin half; `onboard` keeps an onboard estimate 6° off as it is; `--wind-dir` and `--wind` fix what they say.
  - The ground check and the final-fit trigger, on synthetic phase sequences.
  - A synthetic flight goes as CSV through the CLI (`--wind-mode onboard`, direction from the stream) and must produce updates and a final fit.
- **`test_aero_id.py LOG.BFL --wind 0 3 0`**, on a PC. It needs scipy, `support/LogAnalysis` and indiflight_log_tools, and checks:
  - the filter against scipy `sosfilt` and `Signal.dot()`;
  - the fit at one grid point against a dense weighted lstsq over all samples, with `aero_fit`'s aero regressors;
  - grid plus refinement (the `global` grid fit, direction given) against the exact fit at the point found.

  These agree to between 1e-7 and 1e-14.
- **`sim_aero_id.py`**: the SIL end to end against the simulated craft (next section). A flight takes about a minute. The logs are kept in `--out` and reused unless `--refly`.

## End-to-end simulation test

Run on 2026-12-01 (accelerometer `accSmooth`), 9 SIL flights, each fitted in the four wind modes (default options otherwise). Against `accADCafterRpm` (2026-11-30) the lift terms moved by at most 0.6 % (Cxu) and 0.9 % (Czu): the SIL has no motor vibration to alias. On the real LOG00048 the switch matters (force R² 0.36–0.41 → 0.87–0.98, see `support/LogAnalysis/aeroModelComparison.md`). Winds are limited to 3 m/s for now: at 4 to 5 m/s the onboard wind estimator was up to 6.6° off or never valid, and the flights with learning climbed away (see `support/simulation/windWaypointFindings.md`).

```sh
O=obj/aero_id_ablation
# A: throw, learner probing, spin both ways, waypoints     B: ground takeoff, 20 s hover, spin, waypoints
# C: ground takeoff, 20 s hover, waypoints (no spin)
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --jobs 3 --refly --aero-id-args= \
    --sim-args="--throw --learn" --out $O/A_throw_learn_spin            # B: "--hover-time 20", C: "--hover-time 20 --spin-dirs none"
# then on the same logs (no --refly), per mode:
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --aero-id-args="--wind-mode global" --tag global --out $O/A_throw_learn_spin
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --aero-id-args= --true-wind --tag fixed --out $O/A_throw_learn_spin
python support/LogAnalysis/aeroIdAblation.py $O        # the full table (also Cmq, Cnr, psi lift, Phi_rot[0,0])
```

**What runs.**
- The DarkO SIL flies `windSpinTailsitterSim.py ... --waypoints`. Its blackbox log is cut into the serial packets of `blackbox_serial_packets`, decoded by `bbstream_cli` and piped into aero_id, as on the companion.
- The final fit is compared with the simulated `TailsitterPhi`: phi 0.330, Cxu 0.3106, Czu 0.04148, d0 (−0.362, −0.154), lift direction 0°.
- 21,000 to 32,000 samples per flight. `fixed` gets the simulated wind.

| scenario | mode | Cxu err (0 / W / NE) | dir. err (W / NE) | speed err m/s (W / NE) | phi (0 / W / NE) | final fit s (PC) |
|---|---|---|---|---|---|---|
| A throw, prober, spin | onboard | −2.0 / −3.8 / −3.6 % | 0.2 / 0.5° | +0.07 / +0.05 | 0.361 / 0.322 / 0.380 | 0.02–0.03 |
| A throw, prober, spin | global | −1.6 / −0.6 / −1.3 % | 0.0 / 0.2° | −0.00 / +0.01 | 0.330 / 0.299 / 0.316 | 4.0–6.5 |
| A throw, prober, spin | spin | −1.6 / −5.5 / −5.1 % | 0.2 / 0.1° | +0.10 / +0.09 | 0.330 / 0.371 / 0.348 | 1.2–1.5 |
| A throw, prober, spin | fixed | −1.6 / −1.1 / −1.1 % | – | – | 0.330 / 0.327 / 0.322 | 0.19–0.23 |
| B takeoff, spin | onboard | −2.3 / −2.5 / −2.6 % | 0.2 / 0.3° | +0.03 / +0.02 | 0.353 / 0.355 / 0.396 | 0.01–0.02 |
| B takeoff, spin | global | −1.5 / −0.8 / −0.9 % | 0.1 / 0.2° | −0.01 / −0.01 | 0.314 / 0.340 / 0.346 | 3.1–6.8 |
| B takeoff, spin | spin | −1.5 / −0.5 / −3.2 % | 0.0 / 0.1° | −0.02 / +0.04 | 0.314 / 0.341 / 0.360 | 1.7–2.1 |
| B takeoff, spin | fixed | −1.5 / −1.3 / −1.4 % | – | – | 0.314 / 0.346 / 0.348 | 0.19–0.26 |
| C takeoff, no spin | onboard | −2.0 / **−45.7 / +10.9** % | no direction | – | 0.334 / 0.800 / 0.798 | 0.01 |
| C takeoff, no spin | global | −1.7 / −1.8 / −0.3 % | 0.5 / 0.0° | +0.02 / −0.02 | 0.321 / 0.305 / 0.347 | 2.0–4.2 |
| C takeoff, no spin | spin | = global (no spin phase) | | | | |
| C takeoff, no spin | fixed | −1.7 / −1.2 / −1.1 % | – | – | 0.321 / 0.311 / 0.347 | 0.16–0.36 |

- **`global`** is the most accurate: direction within 0.5°, wind speed within 0.02 m/s, Cxu −0.3 to −1.7 %, with or without spin.
- **`spin`** gets the direction right, but the wind speed only to +0.10 m/s, and Cxu then 3 to 5.5 % low. In the spin the airspeed is the wind speed all the time, so the wind speed trades off against the scale of Phi.
- **`onboard`** has the onboard direction error (0.2 to 0.5°) and no refinement; Cxu is 2.0 to 3.8 % low. Without a spin there is no direction: the airspeed is the ground speed, and the fit is useless in wind.
- **`fixed`** (the true wind) leaves Cxu 1.1 to 1.7 % low. That is the bias of the rest of the pipeline (likely the causal 10 Hz filter and the backward differences, not checked). `global` comes out closer than that, because its wind speed absorbs part of it.
- **In every mode with a direction**, d0 is within 0.006 rad, Cmq −1 to −8 %, Cnr −4 to −10 %, and the lift direction from Phi[:2,:2] within 0.15° of 0.
- **The ground check** is not covered: the SIL log starts about 2 s after arming, already climbing. The selftest covers it.
- **What this does not show:** the simulated craft has exactly this model's structure, its wind is constant, and its velocity estimate is good. On a real craft, unmodelled aerodynamics, gusts and the velocity estimate add errors that are not in these numbers.

## Not done yet

- Sending the fit back to the flight controller. See "Return path" in `../README.md`.
- Running on the Pi itself.
- A real flight. The simulated craft has exactly the structure of this model; a real craft does not.
