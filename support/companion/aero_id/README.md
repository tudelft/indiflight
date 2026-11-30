# aero_id: tailsitter model from the live blackbox stream

Fits the full tailsitter model on the companion (Raspberry Pi Zero 2 W) while the craft flies: actuation, body aerodynamics (phi theory) and elevon freestream effectiveness. Input is the CSV that `bbstream_cli` writes to a pipe. Pure Python and numpy; the Pi needs `python3-numpy`.

The model has the structure of `tailsitterGlobalPhi.py` (`support/LogAnalysis/tailsitter_id/global_phi.py`): forces, moments and aerodynamics are fitted together. Besides the model, it estimates the wind speed along the onboard wind direction estimate, and refines that direction.

Why not the `rls` path of `tailsitterFFAero.py` (`offline_rls`, then `aero_fit` on its residual)? That path fits moments only and has no elevon rate terms. It was implemented here first and removed again. On the same 3 m/s SIL log it gave Cmq at +150 %, against −7 % here. Dropping only the servo rate and acceleration terms from this model gives +126 %, so the difference is the model structure, not the wind.

## The model and the fit

`tailsitterGlobalPhi.py` fits with LBFGS, but its model is nonlinear only in phi (inside eta), the elevon zero angles d0 and the wind. For fixed values of these three, everything else is one linear weighted least squares problem. aero_id solves it from Gram matrices of the regressors per flight phase, so it needs no samples for that part. Any choice of phases is a sum of matrices.

- **Actuation**, in force and moment units, with mass and inertia known (target `I Odot + O × I O`). It is the linear superset of GlobalPhi's terms:
  - `w²` and `w² d` per rotor and output. This absorbs d0, and GlobalPhi's sum and difference structure.
  - Servo rate and acceleration (GlobalPhi's `cxdd`, `cydd`, `cmdd`, `cmddd`, `cndd`).
  - Rotor acceleration (`cnwd`) and the rotor gyroscopic terms.
  - The IMU offset from the CG.
- **Aero**: the 12 Phi coefficients plus `Ce_m` and `Ce_n` of `tailsitter_id/aero_fit.py`. The airspeed is `v − wind`, with the inertial velocity `vel` from the log.
- **d0** only enters the elevon freestream terms. Their regressor is stored in two parts, so d0 is chosen at solve time. The default `auto` takes it from the pitch actuation: d0_m = −k_m / kd_m. This assumes that thrust alone makes no pitch moment, which is GlobalPhi's default exclusion of `cmww`.
- **Row weights**: 1/RMS of each output's residual. The first pass uses 1/std of the output. The weights are then held fixed, so that the costs of different grid points and directions are comparable (as `aero_fit.fit_aero_outer`).
- **Signals**: all go through one causal 2nd order Butterworth (`--filter-hz`, 10 Hz as GlobalPhi). Derivatives are backward differences.

### How the grid, `--refine` and the direction search work

No simplex or gradient method is used. Everything is evaluated on grids or by 1-D parabola steps, because one evaluation is cheap: the linear fit is solved from the statistics.

1. **The grid is evaluated in full.**
   - While samples come in, the statistics are accumulated separately for every point of the grid `--wind-speeds` × `--phi-grid`. The defaults are 17 × 5 = 85 points.
   - At a fit, the linear problem is solved at every grid point, in one batched solve, and its weighted residual is computed.
2. **Parabola and interpolation.**
   - A parabola goes through the best grid point and its neighbours, one per axis. Its vertex gives the estimate of Vw and phi between the grid points.
   - The statistics at that point are interpolated from the 3 × 3 neighbouring grid points (Lagrange), and solved.
3. **`--refine N` makes it exact.** The interpolation in step 2 was worth 2 to 4 % on the lift terms.
   - The filtered samples are kept in a buffer (about 50 kB per second of flight, `--buffer-s`).
   - Each refine level computes new, exact statistics from that buffer on a 3 × 3 grid around the current estimate, with a 4 times finer step (0.125 m/s and 0.05 at level 1, then 0.03 m/s and 0.0125). Then steps 1 and 2 are repeated on that grid.
   - Two levels cost about 2 × 9/85 of a full pass over the buffer.
4. **Direction search** (unless `--no-dir-search` or `--wind-speed`).
   - The start is the direction from `--wind-dir`, or otherwise the onboard estimate in the stream.
   - The cost of a direction is the best weighted residual over a coarse speed grid (1 m/s steps, phi fixed), computed from the buffer.
   - It does parabola steps through the cost at ψ−h, ψ and ψ+h, with h = 4°, then 1.5°. Each step size is repeated, up to 4 times, while the vertex falls outside the bracket. That is 7 to 25 evaluations.
   - It never moves more than `--max-dir-change` (20°) from the start. There is no global search: without a start direction, the airspeed is taken as the ground speed, and the output says so.
   - Updates during the waypoints reuse the searched direction while the start stays the same. The final fit searches again.
5. When the direction changes, the grid statistics are rebuilt from the buffer once, taking 0.4 s on a PC. After that they are again accumulated as samples come in.

## Running

```sh
# companion (deployed build directory): UART -> bbstream_cli -> aero_id
./live.sh -d /dev/serial0 -b 2000000 -o ~/aero_id_logs -- --update-every 20
# the same by hand
bbstream_cli -d /dev/serial0 -b 2000000 -o /dev/stdout -H params.csv \
  | ./aero_id.sh --csv - --params params.csv --out fits.jsonl

# PC: replay a log (needs indiflight_log_tools); run from this directory or put it on PYTHONPATH
python -m aero_id --log LOG00001.BFL --update-every 20
python -m aero_id --log LOG00001.BFL --wind-dir 0 1 0 --wind-speed 3     # wind fixed, for tests
```

- **Header values.** `acc_1G`, `blackbox_high_resolution` and `motorOutput` are not in the CSV. When streaming, they come from the CSV that `bbstream_cli -H` writes (`--params`, rewritten for every header). With `--log` they come from the log's own header. Without either, give `--acc-1g` and `--high-res`.
- **Output.** Every fit is one JSON line. It holds:
  - the parameters with names and std, Phi, phi and d0;
  - the wind speed and direction, and where the direction came from;
  - R² per output, the cost over the grid, and the sample counts per phase.

  The summary on stderr prints the lift terms Cxu (Phi 0,0) and Czu (Phi 2,0) first.
- **When it fits.**
  - The final fit runs when WAYPOINT_MODE switches off (plan finished, or switched off) and the craft then hovered for `--hover-time` (below `--hover-speed` and `--hover-rate`).
  - Before that, it fits every `--update-every` s during the waypoints.
  - Without a trigger, it fits at disarm or at the end of the stream.

| option | default | |
|---|---|---|
| `--phases` | all but `other` | phases used, comma separated, or `all` |
| `--wind-dir` | `log` | start direction: `log` (onboard estimate) or `N E D`, the direction the air moves to |
| `--wind-speed V` | estimated | fixes the wind speed and turns off all wind estimation (for tests) |
| `--no-dir-search`, `--max-dir-change` | search, 20° | the direction search around the start |
| `--wind-speeds`, `--phi-grid` | `0:8:0.5`, `0:0.8:0.2` | grids, `a:b:step` or `v1,v2,...`; one value fixes it |
| `--refine` | 2 | levels of exact local grids from the buffer |
| `--d0` | `auto` | or two angles in rad |
| `--filter-hz` | 10 | low-pass of all signals |
| `--uplink TTY`, `--uplink-updates` | off | send the final fit (and the updates) to the FC, see "Return path" in `../README.md` |

**Phases** come from the `fc_phase` log field (`blackbox.c`, `blackboxFcPhase()`) and `tt_active`:

- `launch`: from the throw (state THROWN) to the probing.
- `probing`: the learner query, states DELAY and ACTIVE.
- `recovery`: from the end of the probing to spin mode.
- `spin`: trajectory tracker spin mode.
- `waypoints`: WAYPOINT_MODE, the flag, so the firmware's auto-off at the end of the plan shows.
- `other`: hover between and after these.

Some samples are left out:
- while disarmed, while the throw holds idle, and before the throw is complete;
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

Measured on a PC, with SIL flights of 140 to 190 s at 250 Hz, through `bbstream_cli -f` and a pipe:

- **aero_id:** 2 to 3 s CPU for the samples (about 2 % of one core in real time), 80 MB RSS.
  - The first fit and the final fit, with the direction search, take 0.8 to 1.5 s.
  - Updates during the waypoints take 0.13 to 0.25 s.
  - `bbstream_cli` itself uses 1.2 s and 26 MB.
- **On the Pi:** a Cortex-A53 at 1 GHz is perhaps 5 to 10 times slower. That would be about 20 % of one core, 1 to 2.5 s per update, and about 10 s for the final fit. Not measured yet: `selftest.py` prints the numbers.
- **BLAS threads:** aero_id limits BLAS to one thread (`aero_id/__init__.py`). Otherwise OpenBLAS spun up 9 threads for these small matrices, used 10 times the CPU, and would take cores from the UART reader.

## Tests

- **`selftest.py`** needs only numpy, so it also runs on the Pi.
  - On synthetic samples made with the model (regressors written out independently), the fit recovers the wind speed, phi, d0, Phi and the actuation.
  - From an onboard estimate 6° off, the direction search finds the true direction.
  - `--wind-speed` fixes the wind.
  - A synthetic flight goes as CSV through the CLI and must produce updates and a final fit.
- **`test_aero_id.py LOG.BFL --wind 0 3 0`**, on a PC. It needs scipy, `support/LogAnalysis` and indiflight_log_tools, and checks:
  - the filter against scipy `sosfilt` and `Signal.dot()`;
  - the fit at one grid point against a dense weighted lstsq over all samples, with `aero_fit`'s aero regressors;
  - grid plus refinement against the exact fit at the point found.

  These agree to between 1e-7 and 1e-14.
- **`sim_aero_id.py`**: the SIL end to end against the simulated craft (next section). A flight takes about a minute. The logs are kept in `--out` and reused unless `--refly`.

## End-to-end simulation test

Run on 2026-11-29 with `sim_aero_id.py --winds "0,3,0;2,2,0;-3,0,0;0,-1.5,0" --jobs 4 --refly`, default aero_id options plus `--update-every 20`. Winds are limited to 3 m/s for now: at 4 to 5 m/s the onboard wind estimator was up to 6.6° off or never valid, and the flights with learning climbed away (see `support/simulation/windWaypointFindings.md`).

**What runs.**
- The DarkO SIL flies `windSpinTailsitterSim.py --throw --learn --waypoints` (throw, learner probing, spin in both directions, the waypoint plan).
- Its blackbox log is cut into the serial packets of `blackbox_serial_packets`, decoded by `bbstream_cli` and piped into aero_id, as on the companion.
- The final fit is compared with the simulated `TailsitterPhi`: phi 0.330, Cxu 0.3106, Czu 0.04148, d0 (−0.362, −0.154). The direction search starts at the onboard estimate.
- About 35,000 samples are used per flight: probing 125, recovery 2250, spin 7500, waypoints 18,000 to 25,000.

| wind (m/s, from) | onboard dir. error | searched dir. error | wind speed (true) | phi | Cxu err | Czu err |
|---|---|---|---|---|---|---|
| 3.0, W | 0.3° | 0.3° | 2.990 (3.000) | 0.314 | −0.7 % | −1.1 % |
| 2.8, SW | 1.1° | 0.1° | 2.814 (2.828) | 0.340 | −1.0 % | −1.7 % |
| 3.0, N | 0.4° | 0.1° | 2.984 (3.000) | 0.322 | −0.5 % | −1.0 % |
| 1.5, E | 2.0° | 0.2° | 1.497 (1.500) | 0.301 | −1.1 % | −1.0 % |

- **Other Phi terms:**
  - Force terms and couplings are within 2 %.
  - The rate damping terms are within 10 %. Clp is −3 to +4 %, Cmq −4 to −8 %, Cnr −5 to −6 %. Cnp is +2 to +9 %, the worst, at 1.5 m/s.
- **R²:** 0.995 to 1.000 for the forces, 0.965 to 0.989 for the moments.
- **d0** is within 0.01 rad. **The IMU offset** is within 3 mm of the sim's `IMU(r=...)`.
- **During the waypoints** (every 20 s, from t = 69 s): Cxu is within 3 % and Czu within 3.6 %. Both converge to the final values as the plan goes on.
- **Small biases:** the wind speed is 0.2 to 0.5 % low, Cxu and Czu 0.5 to 1.7 % low, and the rate damping a few % low, in every run. The likely causes are the causal 10 Hz filter and the backward differences, but that has not been checked.
- **Timing (PC):**
  - The first fit and the final fit take 0.9 to 1.8 s, including the direction search of 7 to 13 evaluations.
  - Updates take 0.12 to 0.20 s.
  - aero_id uses 4 to 5 s wall time per flight in total, and 80 MB RSS.
- **Before the direction search**, at 4 m/s with the onboard direction 6.6° off, the lift terms came out +2 % (Cxu) and +3.6 % (Czu).
- **What this does not show:** the simulated craft has exactly this model's structure, its wind is constant, and its velocity estimate is good. On a real craft, unmodelled aerodynamics, gusts and the velocity estimate add errors that are not in these numbers.

## Not done yet

- Using the uplinked model well on the FC. Only the DF mapping (`position_attitude_mapping = DF`) uses it, and DF is untested. In one pair of SIL flights at 3 m/s, DF with the model spent 10 s below 1 m and touched the ground while hovering in the wind; DF without it got down to 0.56 m. A likely cause, not verified: DF takes only its attitude from the model, and its thrust from the acceleration setpoint (the model-based `T_r` is commented out).
- Running on the Pi itself.
- A real flight. The simulated craft has exactly the structure of this model; a real craft does not.
