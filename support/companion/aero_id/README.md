# aero_id: tailsitter model from the live blackbox stream

Fits the full tailsitter model on the companion (Raspberry Pi Zero 2 W) while the craft flies: actuation, body aerodynamics (phi theory) and elevon freestream effectiveness. Input is the CSV that `bbstream_cli` writes to a pipe. Pure Python and numpy; the Pi needs `python3-numpy`.

The model has the structure of `tailsitterGlobalPhi.py` (`support/LogAnalysis/tailsitter_id/global_phi.py`): forces, moments and aerodynamics are fitted together. Besides the model, it estimates the wind (direction and speed) from the whole flight or from the spin phase, or takes it as given.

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

The same steps 1 to 3 run in every mode. Steps 4 and 5 depend on the wind mode (`--wind-mode`, default `direction`; `--wind N E` for `fixed`, `--wind-dir FROM_DEG` for `direction` with a given direction):

| mode | wind direction | wind speed | phi | during the flight (step 4) | at the fit (step 5) |
|---|---|---|---|---|---|
| `global` | searched globally, all fit phases | grid + refinement, all fit phases | grid + refinement, all fit phases | samples into the buffer | everything from the buffer: 2 to 6 s (PC) |
| `spin` | searched globally, spin phase only | grid + refinement, spin phase only | grid + refinement, all fit phases | samples into the buffer | from the buffer: 1.3 to 1.7 s |
| `fixed` | given | given | grid + refinement, all fit phases | samples into the buffer | from the buffer: 0.2 to 0.4 s |
| `direction` (default) | onboard estimate (`wind_dir`), or `--wind-dir`; optionally a local search around it (`--max-dir-change`) | grid + refinement, all fit phases | grid + refinement, all fit phases | samples into the buffer; after the direction lock also into the coarse grid's Gram matrices (the samples from before the lock caught up a few blocks at a time) | refinement levels from the buffer: 0.12 to 0.23 s; with `--max-dir-change` +0.7 s |

### 1. Data ingress

1. **Source.** `bbstream_cli`'s CSV on stdin (`--csv -`, on the companion), or a `.BFL` replayed with indiflight_log_tools (`--log`, on a PC; `--crop START END` cuts it). Only the columns aero_id needs are parsed (`units.needed_columns()`): `time`, `gyroADCafterRpm`, `accSmooth`, `omegaUnfiltered`, `servo_feedback`, `quat`, `vel`, `motor`, `pos[2]`, `fc_phase`, `tt_active`, and for `direction` mode the onboard wind estimate `wind_dir`, `wind_state`.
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
2. **One fit**, at the falling edge of WAYPOINT_MODE; if there is none, at disarm or at the end of the stream.

### 4. Pre-computing, during the flight

The labelled, filtered samples are appended to the buffer (float32, about 50 kB per second of flight). Nothing else is computed: every Gram matrix needs the wind, which is only known at the fit.

### 5. Solving, at the fit

**The linear core** is the same in every mode and step. For one wind vector and one phi, the model is linear in all other parameters (see "The model and the fit"). The Gram matrices of its regressors give the normal equations of a weighted least squares problem.
- **Row weights:** 1/RMS of each output's residual. The first pass uses 1/std of the output, and the weights are then held fixed, so that the costs of different grid points and directions are comparable.
- **d0:** `auto` takes it from the pitch actuation, iterated 3 times.
- **Grids:** the Gram matrices are computed from the buffer for every point of a grid, per output row and per phase (`model.Statistics`), and all points are solved in one batched solve. The weighted residual of each point is its cost.

No simplex or gradient method is used: everything is grids and parabolas.

**The grid fit** (`Estimator._grid_fit`), used for the wind speed and phi:
1. Cost on the grid `--wind-speeds` × `--phi-grid` (17 × 5 = 85 points), or on a single wind speed if it is given.
2. Minimum of a quadratic in both axes through the best point's 3 × 3 neighbourhood (`_vertex`). Wind speed and phi are correlated, so a parabola per axis would miss the floor of the cost valley.
3. `--refine` (2) levels: the cost on a 3 × 3 grid around that minimum with a 4 times finer step (0.125 m/s and 0.05, then 0.03 m/s and 0.0125), and step 2 again.
4. One exact fit at the last minimum. Its result is the fit; the std of wind speed and phi comes from the curvature of the last quadratic.

**Per mode:**
- **`global`:**
  1. **Direction.** The cost of a direction is the least weighted residual over a coarse speed grid (1 m/s steps, phi fixed at the middle of its grid). The Gram matrices for it are computed from the buffer.
     - It is evaluated every 30°.
     - Around the best one, parabola steps through ψ−h, ψ, ψ+h follow, with h = 4° and then 1.5°, each repeated while the vertex lies beyond the bracket, at most 30° from the best. That is 20 to 40 evaluations.
     - If the best speed is below 0.5 m/s, there is no direction to find, and the wind is zero.
  2. **Wind speed and phi:** the grid fit along that direction, on all fit phases.
- **`spin`:** `global` steps 1 and 2 on the spin samples only (all fit phases if there was no spin), which gives the wind direction and speed. Then the grid fit with that wind, on all fit phases, for phi.
- **`fixed`:** the grid fit with the given wind, on all fit phases, for phi.
- **`direction`:** no direction search; the direction is never refined.
  - **Lock.** With `--wind-dir` the direction is locked from the first sample. Otherwise it is the onboard estimate (`wind_dir`, from, 0.1°), locked as soon as it is valid (`wind_state` bit 1 or 2) and the spin sampling has stopped (bit 0 clear), at the latest when the waypoints start. A later change of more than 2° is only warned about. Without a valid estimate by the fit, the direction is searched as in `global`.
  - **Live Gram matrices.** At the lock, the Gram matrices of the coarse speed × phi grid along that direction start: every new sample is added as it comes in, and the buffered samples from before the lock are added a few blocks per incoming block (`catchup`, 4 blocks of 64 rows), so no single block stalls the stream. They are the same float32 values as in the buffer, so the result equals a rebuild from it (to rounding).
  - **At the fit** only the refinement levels (3 × 3 grids) and the exact fit are computed from the buffer. The coarse level was 75 % of the fit.
  - **Local search** (`--max-dir-change DEG`, off by default): the parabola steps of `global` (4° and 1.5°) around the locked direction, at most DEG from it, each step one coarse speed grid from the buffer (about 7 evaluations, 0.7 s on the PC). If it moves the direction by more than 0.5°, the live coarse grid does not hold any more and is rebuilt from the buffer (+0.7 s). Below 0.5 m/s it keeps the lock.

## Running

```sh
# companion (deployed build directory): UART -> bbstream_cli -> aero_id
./live.sh -d /dev/serial0 -b 2000000 -o ~/aero_id_logs
# the same by hand
bbstream_cli -d /dev/serial0 -b 2000000 -o /dev/stdout -H params.csv \
  | ./aero_id.sh --csv - --params params.csv --out fits.jsonl

# PC: replay a log (needs indiflight_log_tools); run from this directory or put it on PYTHONPATH
python -m aero_id --log LOG00001.BFL                        # --wind-mode direction (onboard estimate)
python -m aero_id --log LOG00001.BFL --max-dir-change 20     # plus a local direction search at the fit
python -m aero_id --log LOG00001.BFL --wind-dir 270          # direction given (wind from the W)
python -m aero_id --log LOG00001.BFL --wind-mode global
python -m aero_id --log LOG00001.BFL --wind-mode spin
python -m aero_id --log LOG00001.BFL --wind 0 3               # wind fixed (tests; 0 0 indoors)
python -m aero_id --log LOG00048_autoId.BFL --crop 20 90      # a log without fc_phase: crop by hand
python -m aero_id --log LOG00001.BFL --plots plots/           # plus PNGs of every fit (needs matplotlib)
python -m aero_id --log LOG00001.BFL --prime INDOOR_PROBER.BFL --prime-save primer.npz   # primer, see below
python -m aero_id --log LOG00001.BFL --plots show             # the same in interactive windows (zoom, pan)
```

- **Header values.** `acc_1G`, `blackbox_high_resolution`, `motorOutput` and `acc_lpf_hz` are not in the CSV. When streaming, they come from the CSV that `bbstream_cli -H` writes (`--params`, rewritten for every header). With `--log` they come from the log's own header. Without either, give `--acc-1g`, `--high-res` and `--acc-lpf-hz`.
- **Output.** Every fit is one JSON line. It holds:
  - the parameters with names and std, Phi, phi and d0;
  - the wind speed and direction, and where they came from;
  - R² per output, the cost over the grid, and the sample counts per phase.

  The summary on stderr prints the lift terms Cxu (Phi 0,0) and Czu (Phi 2,0) first. With `--prime`, the
  first line is `"kind": "primer"` (files, samples, fixed terms, `key_terms_ok`), written at startup before the
  stream is read, so it can be checked before takeoff; every fit line carries the same `primer` record.
- **Bench test of the uplink.** `python3 -m aero_id.uplink /dev/serial0 fits.jsonl --seconds 10` sends the last
  final fit of a `--out` file. The FC takes it disarmed too and keeps it until the next disarm; arm (props off)
  while `live.sh` records, then `ext_model_id`/`ext_model_status` in the log show the ack. The outdoor sequence
  and its checks: `support/LogAnalysis/aeroIdPrimer.md`.
- **When it fits.**
  - The final fit runs at the falling edge of WAYPOINT_MODE (the `fc_phase` flag): the plan is finished, so the firmware switched the mode off and holds the last waypoint in position mode (`updateWaypointMode()`), or the pilot switched it off earlier (position mode arrests the motion). The pilot then turns the switch off; the mode stays off until the switch is cycled.
  - After the final fit (the one that is uplinked) the samples keep going in, e.g. the aero waypoint plan that an applied model starts on the FC. When the log ends (a disarmed row, no rows for `--post-pause` seconds, which is what bbstream_cli does at disarm, the end of the stream, or a new log), one more fit on everything is written as `"kind": "post"`. It is never uplinked.
  - Without a trigger, it fits at disarm or at the end of the stream.

| option | default | |
|---|---|---|
| `--phases` | all but `other` | phases used, comma separated, or `all` |
| `--wind-mode` | `direction` | `direction`, `global` or `spin`, see above |
| `--wind-dir FROM_DEG` | | `direction` mode with this direction (where the wind comes from) instead of the onboard estimate |
| `--max-dir-change DEG` | 0 (off) | `direction` mode: local direction search around the lock at the fit |
| `--wind N E` | estimated | fixes the wind, no estimation (tests; `0 0` indoors) |
| `--min-height` | 0.3 m | without a throw: ground check above the arming point, 0 = off |
| `--crop START END` | | with `--log`: only that span (s from the first sample) |
| `--wind-speeds`, `--phi-grid` | `0:8:0.5`, `0:0.8:0.2` | grids, `a:b:step` or `v1,v2,...`; one value fixes it |
| `--refine` | 2 | levels of finer local grids from the buffer |
| `--d0` | `auto` | or two angles in rad |
| `--filter-hz` | 10 | low-pass of all signals |
| `--uplink TTY` | off | send the final fit to the FC, see "Return path" in `../README.md` |
| `--plots DIR` | off | `show`: interactive windows (the time axes of all windows zoom together; the processing waits until they are closed). Else PNGs of every fit, `DIR/<kind>_<time>s_*.png`, from the samples of the fit phases (needs matplotlib, imported only then): `rows` (target and model over time, R² also after a 2 Hz zero-phase low-pass of both), `contributions` (the model split into rotors w², elevon prop wash w² d, elevon freestream Ce, Phi aero, the rest), `airspeed` (ground and air speed, body airspeed, angle of attack, elevons with d0), `residuals` (against airspeed) and `cost` (coarse wind speed x phi grid) |
| `--prime FILE` | off | primer: a log with known zero wind (prober and recovery flown indoors), .BFL or the .npz of `--prime-save`; repeatable. In free flight the controller makes most of the moment excitation itself (gusts, noise), which biases the moment actuation; the prober excites open loop. See `aero_id/prime.py` |
| `--prime-mode` | `fix` | `fix`: the moment actuation terms (Mx, My, Mz rows) and so d0 come from a fit on the primer alone and are fixed in the flight's fit, which has only the flight's samples (forces, IMU offset, Phi, Ce_m, Ce_n, wind, phi). `joint`: the primer samples go into the flight's fit, with airspeed = ground speed; in the SIL their high body rates (throw recovery) pulled phi from 0.32 to 0.19 and the wind by 5 % |
| `--prime-phases` | `auto` | phases of the primer that are used; `auto`: probing and recovery if it has them, else all its flight samples (a hover flown by hand, without throw, spin or waypoints, is all `launch`; ground contact below `--min-height` is left out) |
| `--prime-save NPZ` | | save the primer samples (filtered, labelled; numpy only) for the companion, which has no indiflight_log_tools |
| `--post-pause S` | 2 | `--csv`: no rows for S seconds = the log ended: the 'post' fit (on everything, not uplinked). 0: only at a disarmed row or the end of the stream |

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

### Replaying a SIL flight on the companion, in real time

This tests the deployed pipeline on the Pi without the FC. A SIL flight is fed through a pseudo-serial port into
`live.sh`, unchanged. `pv` paces the stream at the log's rate. This covers the tty code, the Pi's CPU, and the live
part of `direction` mode (the lock and the catch-up while data keeps arriving). The packet file comes from
`sim_aero_id.py`; its fit on the PC, in the same run directory, is the reference.

```sh
# PC, repo root
python support/companion/aero_id/sim_aero_id.py --winds "0,3,0"   # -> obj/sim_aero_id/w0_3_0/stream.pkt
scp obj/sim_aero_id/w0_3_0/stream.pkt pi@<pi>:

# Pi (once: sudo apt install socat pv)
socat pty,raw,echo=0,link=/tmp/ttyFC pty,raw,echo=0,link=/tmp/ttyPI &
cd ~/aero_id/build-aarch64-linux-gnu && ./live.sh -d /tmp/ttyPI -b 115200 -o ~/aero_id_logs &
sleep 1                                        # bbstream flushes the input when it opens the port: reader first
RATE=$(( $(stat -c%s ~/stream.pkt) / 100 ))    # bytes/s; 100 = flight length in s (the SIL flights are 70-110 s)
pv -L $RATE ~/stream.pkt > /tmp/ttyFC
```

- A pty has no baud rate, so `-b 115200` avoids the custom-baud ioctl.
- `live.sh` writes the received log, the header values and the fits to `~/aero_id_logs/<time>.*`.
- Compare `<time>.fits.jsonl` with `fits.jsonl` of the PC run.
- To also test the Pi's UART, feed `/dev/serial0` from a USB-serial adapter (2 Mbaud, e.g. FT232R) on the PC: `stty -F /dev/ttyUSB0 2000000 raw -echo; pv -L $RATE stream.pkt > /dev/ttyUSB0`, with `live.sh -d /dev/serial0 -b 2000000` on the Pi.
- Not covered: the FC's header repeats (`sim_aero_id.py` sends only the data channel, so a late start of the Pi cannot be tested), its packet boundaries (one packet per `blackboxUpdate()`, here every 240 bytes), and packets dropped by the FC.

## Resources

Measured on a PC, with the SIL flights above (70 to 110 s at 250 Hz), through `bbstream_cli -f` and a pipe:

- **While streaming:** filtering (PT2 and Butterworth, 17 channels), phases and the buffer, about 2 % of one core in real time. The buffer is about 50 kB per second of flight.
- **The final fit:** `direction` 0.2 s (0.12 to 0.17 s with phi fixed; one thread); `fixed` 0.2 to 0.3 s; `spin` 1.3 to 1.7 s (direction and speed from the 7,500 spin samples); `global` 2 to 6 s (direction search over all 20,000 to 32,000 samples, 20 to 40 evaluations).
- **On the Pi:** a Cortex-A53 at 1 GHz is perhaps 10 to 25 times slower (estimated, see `support/LogAnalysis/aeroModelComparisonPhi0.md`): `global` would take 25 s to 2 minutes after the waypoints end, `direction` 2 to 6 s. `direction` moves about 0.7 s (PC) of work per flight into the flight itself, most of it in the catch-up right after the lock. Not measured yet: `selftest.py` prints the numbers. If it is too slow, the direction search's coarse speed grid and the number of headings are the knobs.
- **BLAS threads:** aero_id limits BLAS to one thread (`aero_id/__init__.py`). Otherwise OpenBLAS spun up 9 threads for these small matrices, used 10 times the CPU, and would take cores from the UART reader.

## Tests

- **`selftest.py`** needs only numpy, so it also runs on the Pi.
  - On synthetic samples made with the model (regressors written out independently), `global` recovers the wind direction and speed, phi, d0 and Phi; with the exact wind also the actuation. (Noise free, the cost near the optimum is cancellation noise of the Gram matrices, so the joint grid stops at phi 0.324 instead of 0.330, which moves weakly excited servo rate terms by up to 15 %.)
  - `spin` finds the wind from the spin half; `--wind` fixes it, also along a direction 6° off.
  - The ground check and the final-fit trigger, on synthetic phase sequences.
  - A synthetic flight goes as CSV through the CLI (`--wind 0 3`) and must produce exactly one final fit; with a second waypoint plan after it, a 'post' fit when the pipe pauses.
- **`test_aero_id.py LOG.BFL --wind 0 3 0`**, on a PC. It needs scipy, `support/LogAnalysis` and indiflight_log_tools, and checks:
  - the filter against scipy `sosfilt` and `Signal.dot()`;
  - the fit at one grid point against a dense weighted lstsq over all samples, with `aero_fit`'s aero regressors;
  - the grid fit (direction given) ends at the minimum of the exact cost on a 3 × 3 grid finer than its last level.

  These agree to between 1e-7 and 1e-14.
- **`sim_aero_id.py`**: the SIL end to end against the simulated craft (next section). A flight takes about a minute. The logs are kept in `--out` and reused unless `--refly`.

## End-to-end simulation test

`support/LogAnalysis/aeroIdAblation.md` has the write-up, the commands to reproduce it and the full
table. It covers 9 SIL flights (throw + prober + spin, takeoff + spin, takeoff without a spin;
no wind, 3 m/s from the W, 2.83 m/s from the NE), each fitted in every wind mode and checked against
the simulated craft.

**What runs.**
- The DarkO SIL flies `windSpinTailsitterSim.py ... --waypoints`. Its blackbox log is cut into the serial packets of `blackbox_serial_packets`, decoded by `bbstream_cli` and piped into aero_id, as on the companion.
- The final fit is compared with the simulated `TailsitterPhi`: phi 0.330, Cxu 0.0955, Czu 0.0078 (until 2026-12: 0.3106, 0.04148), d0 (−0.362, −0.154), lift direction 0°.

**Results (2026-12-01):**
- **`direction` (default):** with a spin it is as accurate as `global` (Cxu −0.8 to −2.1 %, onboard direction within 0.2°) and takes 0.16 to 0.24 s after the flight instead of 1.7 to 3.8 s. Without a spin it is `global`.
- **`spin`:** its wind speed comes from the spin alone and can be off (+0.05 m/s, Cxu −3.5 % in one flight).
- **`fixed`:** with the true wind, Cxu is 1.1 to 1.7 % low. That is the bias of the rest of the pipeline.
- **All modes:** d0 is within 0.006 rad and the lift direction within 0.11°.
- **Not covered:** the ground check (the SIL log starts after arming, already climbing; the selftest covers it), and a real craft's unmodelled aerodynamics, gusts and velocity estimate.

## Not done yet

- Using the uplinked model well on the FC. The DF mapping (`position_attitude_mapping = DF`) uses the aero model and the thrust constants, and DF is untested; the tailsitter INDI uses only the elevon freestream ratio `Ce / w2d` and the wind (`ext_model_use_elevon`). In one pair of SIL flights at 3 m/s, DF with the model spent 10 s below 1 m and touched the ground while hovering in the wind; DF without it got down to 0.56 m. A likely cause, not verified: DF takes only its attitude from the model, and its thrust from the acceleration setpoint (the model-based `T_r` is commented out).
- Running on the Pi itself.
- A real flight. The simulated craft has exactly the structure of this model; a real craft does not.
