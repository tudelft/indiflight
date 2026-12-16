# Notes for coding agents

Indiflight is a Betaflight fork. Settings live in parameter groups (PGs). The CLI,
blackbox header and defaults are wired up by hand, so a new setting has to be added
in several places.

## Adding or modifying a profile setting

Example: the position profile (`positionProfile_t`, `PG_POSITION_PROFILE`), e.g.
`position_use_thrust_attenuation` / `use_spf_attenuation`. The INDI (`indiProfile_t`,
`PG_INDI_PROFILE`), PID (`pidProfile_t`) and rate profiles follow the same pattern.
To add a setting, `grep` for an existing sibling and copy each of its occurrences.

1. **`src/main/fc/parameter_names.h`**: add the CLI name next to its siblings:
   `#define PARAM_NAME_POSITION_FOO "position_foo"`.
   CLI names are lowercase snake_case and start with their group's prefix.

2. **Profile struct header** (e.g. `src/main/flight/pos_ctl.h`):
   - Add the stored field to the profile struct (`positionProfile_t`). Use only
     integer types (`uint8_t`/`int8_t`/`uint16_t`/`int16_t`/`uint32_t`); the CLI
     has no float type. Store scaled integers (e.g. `* 10`, `cm/s`) and write the
     unit in a comment.
   - Fields above the `// --- inaccessible from CLI` comment are exposed; fields
     below it are not.
   - If the code uses a runtime copy in SI units/`float`/`bool`, also add the field
     to the runtime struct (`positionRuntime_t`).

3. **Profile source** (e.g. `src/main/flight/pos_ctl.c`):
   - Set the default in the reset function (`pgResetFn_positionProfiles`). This
     must happen for every profile index.
   - Convert into the runtime struct in `initPositionRuntime()`, e.g.
     `posRuntime.foo = p->foo * 0.01f;`. This function runs at init and on
     profile change.
   - Use the runtime value (`posRuntime.foo`) in the control code, not the PG.
   - **Bump the PG version** (last argument of `PG_REGISTER_ARRAY_WITH_RESET_FN(...)`)
     whenever the struct layout changes (field added, removed, reordered or retyped).
     Users' stored values for that PG then reset to defaults; mention this to the
     user.

4. **`src/main/cli/settings.c`**: add an entry to `valueTable[]` in the matching
   `#ifdef` block, next to its siblings:
   ```c
   { PARAM_NAME_POSITION_FOO, VAR_UINT8 | PROFILE_POSITION_VALUE, .config.minmaxUnsigned = { 0, 1 }, PG_POSITION_PROFILE, offsetof(positionProfile_t, foo) },
   ```
   - The `VAR_*` type must match the struct field's type.
   - The section flag must match the profile: `PROFILE_POSITION_VALUE`,
     `PROFILE_INDI_VALUE`, `PROFILE_VALUE` (PID), `PROFILE_RATE_VALUE`, or
     `MASTER_VALUE` for non-profile configs.
   - Use `.config.minmax` for signed types and `.config.minmaxUnsigned` for unsigned.
   - Booleans: this codebase uses `uint8_t` with `minmaxUnsigned = { 0, 1 }`.
     `MODE_LOOKUP` with `TABLE_OFF_ON` (ON/OFF strings) is the alternative.

5. **`src/main/blackbox/blackbox.c`**: log the value in the header, next to its
   siblings (position profile values use `posProfile->...`):
   ```c
   BLACKBOX_PRINT_HEADER_LINE(PARAM_NAME_POSITION_FOO, "%d", posProfile->foo);
   ```

6. **`configs/profiles/*.txt`**: Add the new config option(s) with default setting
   at the appropriate places (if any).

To **modify** a setting (rename, change range, type or default), apply the change
consistently across all of these places. A retype also needs a PG version bump.
A rename changes the CLI name, so old `diff`/`dump` files will no longer apply it.

## Position control structure

`flight/pos_ctl.c` holds the position profile, waypoints and the
position -> velocity -> acceleration setpoint cascade (`updatePosCtl()`).
The mapping from the inertial acceleration setpoint (`accSpNedFromPos`) to
attitude/thrust/rate setpoints is selected per position profile with
`position_attitude_mapping` and lives in its own file:

- `NDI`  `flight/pos_att_ndi.c`: multirotor dynamic inversion (default).
- `INDI` `flight/pos_att_indi.c`: incremental with yaw constraint, hybrids, untested.
- `DF`   `flight/pos_att_df.c`: differential flatness, Tal (2022), incremental
  (measured minus modelled force at 3 Hz). Its craft model is in the position
  profile, per mass: `position_df_phi` (aero, 0 = none) and `position_df_k`
  (thrust per omega^2 per actuator, set by the learner from the spf RLS in
  `updateLearnedParameters()`). Defaults are the old DarkO values. Default
  mapping with `INDI_IS_TAILSITTER` or `LEARNER_IS_TAILSITTER`. DF ignores the
  axial force `Phi[2][2]` (Czw), also the companion's: it is not identifiable in
  flight. No controller uses Czw; the tailsitter sims use 0.014 (outdoor fits).
  DF has its own speed and acceleration limits (`position_df_max_horizontal_speed`
  ... `position_df_max_downwards_accel`) and P and D gains (`position_df_horizontal_p`
  ... `position_df_vertical_d`, also used by the trajectory tracker; DF has no I term);
  NDI and INDI use `position_max_*` and `position_horizontal_p` ... `position_vertical_d`.
  `posLimits()` and `posGains()` return the set of `posActiveAttitudeMapping()`, so they follow
  the in-flight switch to DF with the companion's model. The learner writes its learned
  gains into both sets. The profiles set the DF gains equal to the NDI ones, except the
  DarkO TTH profiles (DF 12/10, NDI 25/22 horizontally and 50/50 vertically). A tailsitter in
  forward flight can't brake or turn like one in hover: the DarkO TTH profiles fly DF in
  position profile 0 with 1600 cm/s^2 horizontally (1200 in the SIL results of
  `support/simulation/tagWaypointRepro.md`, where 600 halved the speed on the aero plan) and
  keep 600 for NDI. Their learned position profile 2 has lower limits (500 cm/s horizontally,
  100 cm/s vertically). DarkO_TTH_GPS_BBStream maps NDI in position profile 0 and flies DF only once
  the companion's model is applied (`ext_model_switch_df`): with DF and the old `position_df_phi` the
  SIL craft fell to the ground on the fast 12 m legs (`support/LogAnalysis/aeroIdPrimer.md`).

The integral of the velocity error (`posIntegralAccNed()`) is shared by
`posGetAccSpNed()` and the trajectory tracker (also in spin mode); the tracker
also takes its P and D gains from the position profile. `position_integral_frame`:
`BODY` (default, all profiles) is the integrator from before 2026-12, in the
tilted hover frame, reset when the tracker stops. `NED` is one in NED
(`position_horizontal_i`/`vertical_i`, wind and thrust mismatch), `NED_HEADING`
adds a horizontal one in the heading frame (`position_horizontal_body_i`,
craft-fixed forces); both are kept when the tracker stops. Without yaw rate the
two share the correction by their gain ratio; while spinning, a NED force ends
up in the NED one. With `position_attitude_mapping = DF` the integral is off
(DF is incremental), whatever the gains.

New mappings get a file `pos_att_<name>.c`, a prototype in `flight/pos_att.h`,
a `position_attitude_mapping_t` value with a matching entry in
`lookupTablePositionAttitudeMapping` (`cli/settings.c`), a case in
`updatePosCtl()`, and both lists in `make/source.mk`.

## Wind direction estimator (trajectory tracker spin mode)

`flight/wind_estimator.c`, compiled with `USE_TRAJECTORY_TRACKER`. While the
spin mode (`initSpinTrajectoryTracker()`, keyboard `9`, then `2`/`3` for the
yaw rate, or the TRAJECTORY switch, see the waypoint mode notes) is in control,
it fits the horizontal thrust axis (-z of the hover
frame, `getHoverAttitudeQuaternion()`) in NED against the heading:
mean + harmonics up to `WIND_EST_HARMONICS` (least squares in running-mean
form, one shared 5x5 normal matrix for N and E). The mean term points upwind
(`wind_dir` = where the wind comes FROM); the co-rotating 1st harmonic is the
body-fixed tilt (`wind_bias`). Spinning rotates the mean by a few degrees with
opposite sign per spin direction, so there is one fit per yaw-rate sign and
the estimate averages them once both are valid (`wind_state` bits). Wind speed is not observable (unknown drag).
`initSpinTrajectoryTracker()` resets it, `updatePosCtl()` feeds it
(`spinTracking`). Tuning is compile-time (`WIND_EST_*` in `wind_estimator.h`,
overridable with `-D`), logged in the blackbox header. The core
(`windEstCore*`) has no flight controller dependencies and compiles on the
host without `USE_TRAJECTORY_TRACKER`. SIL check (about 25 s, prints the
error against the true wind):

```sh
make TARGET=MOCKUP PROFILE=DarkO_TTH_Opti YES=y
python support/simulation/windSpinTailsitterSim.py --sil obj/main/indiflight_MOCKUP.so \
    --sil-profile-txt configs/profiles/DarkO_TTH_Opti.txt --throw --no-vis --no-real-time \
    --wind 0 3 0 --spin-dirs both --analyse
```

## Companion model identification (aero_id)

`support/companion/aero_id/` (Python + numpy, runs on the Pi on bbstream's CSV) fits the
tailsitter model with the structure of `tailsitterGlobalPhi.py` (`tailsitter_id/global_phi.py`):
actuation + phi-theory aero + elevon freestream in one linear fit from per-phase Gram matrices
(`aero_id/model.py`). The aero regressors follow `tailsitter_id/aero_fit.py`: change them together.
The wind has four modes (`aero_id/pipeline.py`, `Estimator`): `direction` (default; direction from
the onboard estimate `wind_dir`/`wind_state`, locked once valid and the spin sampling stopped, or from
`--wind-dir`; `--max-dir-change` adds a local search around it at the fit; global search if there is
no valid estimate), `global` (direction searched globally, every 30 deg then parabola steps, and speed
on all fit phases), `spin` (as global, wind from the spin phase only) and `--wind N E` (fixed). During the flight the samples go into a buffer; everything is computed from it at the fit
(grid, 2-D quadratic vertex, finer grids, exact fit at the vertex). Only `direction` builds the coarse
grid's Gram matrices live after the lock (with a chunked catch-up of the buffer), so its fit computes
only the refinement levels. If the `wind_state` bits change, update `WIND_SAMPLING`/`WIND_VALID` in
`pipeline.py`. `--prime` (`aero_id/prime.py`, results in `support/LogAnalysis/aeroIdPrimer.md`) adds a log with known zero wind (indoor prober + recovery):
`fix` (default) fixes the moment actuation terms from a fit on it alone, `joint` fits its samples (flag `calm`:
airspeed = ground speed) with the flight's; fixed parameters are `FitConfig.fixed` (solved on the right-hand side
in `_solve_batch()`). The final fit runs at the falling
edge of WAYPOINT_MODE in `fc_phase`. The accelerometer is `accSmooth` (onboard PT2 at `acc_lpf_hz`
before the blackbox decimation, so no aliased vibration); all other channels get the same PT2 in
`aero_id/filters.py`, then the 10 Hz Butterworth. The README has the step-by-step data flow per mode. d0 comes from the pitch actuation (`-k_m / kd_m` of the My row,
all phases, see the README). Flights without throw and prober are 'launch' + 'spin' + 'waypoints';
without a throw, samples below `--min-height` above the (resting) arming point are left out as
ground contact.

Phases come from the `fc_phase` blackbox field (`blackboxFcPhase()` in `blackbox.c`: throw,
learner query and catapult state + 1, ARMED, POSITION/WAYPOINT/LEARNER_MODE, throw idle hold);
if those states or flags change, update `aero_id/phases.py`. The learner query probes in
`DELAY` and `ACTIVE` alike. If the sim craft in `windSpinTailsitterSim.py` changes, update the
true values in `aero_id/sim_aero_id.py`. Checks:

```sh
python3 support/companion/aero_id/selftest.py           # numpy only, also on the Pi
python support/companion/aero_id/test_aero_id.py LOG.BFL --wind 0 3 0   # vs the reference code
python support/companion/aero_id/sim_aero_id.py --winds "0,3,0;2,2,0"   # SIL end to end vs truth
python support/companion/aero_id/sim_aero_id.py --winds "0,3,0" --sim-args="--hover-time 20"  # ground takeoff, spin, no prober
python support/LogAnalysis/aeroIdAblation.py obj/aero_id_ablation_c   # table of the modes (sim_aero_id --tag MODE)
```

`test_aero_id.py` needs a SIL log from `windSpinTailsitterSim.py --throw --learn --waypoints`.
Without `--throw --learn` (`sim_aero_id.py --sim-args="--hover-time 20"`) the sim arms on the ground,
climbs to the position hold and flies spin and waypoints with the known controller (profile 0, INDI
profile 0). `--set` settings are saved and the firmware re-initialised before arming; without that
only the stored values (and the log header) changed, not `posRuntime`/`indiRun`. The
ablation of the wind modes (9 flights, all modes, against the truth) with its commands and results is
`support/LogAnalysis/aeroIdAblation.md`; rerun it when the fit or the wind handling changes.
Deploy with the cross-compiler container like bbstream (`--wd=support/companion/aero_id`).
To run a SIL flight through the deployed pipeline on the Pi in real time (socat pty + `pv` into `live.sh`), see
"Replaying a SIL flight on the companion" in the aero_id README.

## External model uplink (ext_model)

`flight/ext_model.c` (`USE_EXT_MODEL`, needs `USE_BLACKBOX`) receives a craft model from the
companion on the RX line of the blackbox UART (packet mode opens the port `MODE_RXTX`). The wire
format is in `ext_model.h` and `support/companion/aero_id/aero_id/uplink.py`: change them together,
and regenerate the golden vector, which is in both `src/test/unit/ext_model_unittest.cc` and
`aero_id/selftest.py`. A new layout gets a new `EXT_MODEL_LAYOUT` number. The setting is
`ext_model_mode` (`PG_EXT_MODEL_CONFIG`, 0 off, 1 shadow, 2 apply). The ack goes into the blackbox
fields `ext_model_id` and `ext_model_status`. Layout 2 is layout 1 with Cyu and Czv appended.
Layout 3 appends the elevon prop-wash terms My_w2d_0/1, Mz_w2d_0/1.
The consumers use `extModelApplied()`, which returns NULL unless the model is applied: in mode 2,
armed, and not during the learner query, the catapult launch or the throw idle hold. With
`ext_model_mode = 0` nothing below happens (the behaviour of tag `valkenburg-2026-12-04`).
- `pos_att_df.c` takes K (and Phi with `ext_model_use_phi`) from the model instead of
  `posRuntime.df_phi`/`df_k` (overridden locally) and the wind for the airspeed.
- `ext_model_switch_df`: `posActiveAttitudeMapping()` (`pos_ctl.c`) is DF while the model is applied,
  whatever `position_attitude_mapping` says (so the integrators are off too). DF starts its 3 Hz
  filters in steady state when it takes over in flight (also after a profile change).
- `ext_model_waypoints`: a newly applied fit id starts the aero waypoint plan (`positionWaypointsAero`,
  also `position_waypoint_plan = 2`): first waypoint at the current north/east, absolute altitude
  35 m (local NED), never turned into the wind. It starts at once if `WAYPOINT_MODE` is on; if the
  waypoint switch is still on after the plan before finished, `core.c` switches the mode back on
  (`posWaypointAeroPlanPending()`; the MOCKUP does it in `pos_ctl.c`); with the switch off it waits
  for its next rising edge.
- `ext_model_use_elevon`: the tailsitter INDI (`indi.c`) takes the elevon freestream/prop-wash ratio
  (`extModelElevonRatios()`: Ce_m / My_w2d for pitch and x force, Ce_n / Mz_w2d for yaw) instead of
  `indi_tails_freestream` (INDI profile, (rad/s)^2 per (m/s)^2, default 5491 = 0.5 rho A_prop / k of the sim
  craft, the value hardcoded until 2026-12), and subtracts the model's wind from the speed it schedules on.
  The profile ratio multiplies V_z^2, a learned one aero_id's regressor `|V| max(-w, 0)` (smaller by about
  cos(angle of attack), so the two values are not interchangeable).
- Lift frame: DF turns Phi about body z so that the x-y coupling (Phi 0,1, Cyu) vanishes and
  Phi[0][0] is the larger one (`dfLiftFrame()`, as `lift_direction()` in
  `support/LogAnalysis/aeroModelComparison.py`); the model and the inversion use that frame and the
  attitude setpoint is turned back by the same angle. Yaw setpoints are taken as yaws of the lift frame
  (in forward flight that is the flight direction; in hover the body x is psi off), the current yaw
  is that of the lift frame too. A no-op (psi = 0) for a Phi without Cyu and
  Phi[0][0] >= Phi[1][1]. The parser task is `TASK_EXT_MODEL`;
the MOCKUP runs it from `tick()` and takes bytes through `extModelMockupRx()`
(`windSpinTailsitterSim.py --ext-model fits.jsonl`).
SIL of the whole sequence (fit from a first flight, sent 3 s after the plan of the second one, DF
switch, aero plan; without `--throw --learn`, whose plan does not finish in the SIL):

```sh
python support/companion/aero_id/sim_aero_id.py --winds "0,3,0" --out obj/sim_dfswitch   # -> w0_3_0/fits.jsonl
cd obj/sim_dfswitch/flight2 && python ../../../support/simulation/windSpinTailsitterSim.py \
    --sil ../../main/indiflight_MOCKUP.so --sil-profile-txt ../../../configs/profiles/DarkO_TTH_Opti.txt \
    --hover-time 20 --no-vis --no-real-time --waypoints --wind 0 3 0 --waypoint-time 180 \
    --ext-model ../w0_3_0/fits.jsonl --ext-model-after-waypoints 3 --set ext_model_mode=2
```

## Fault recorder (hard faults)

`fc/hardfaults.c`: all fault vectors (and `Default_Handler` in the H7 startup files) enter the naked
`faultHandlerEntry()`, which switches to its own stack and calls `hard_fault_handler_c()`. That records
pc/lr/registers/CFSR/HFSR/MMFAR/BFAR/stack into `.persistent_data` RAM, starts the IWDG (1 s), calls the
unchanged `stopMotors()` once and resets (H7 only; elsewhere it freezes). The next boot copies the record
into `PG_FAULT_LOG` (`faultRecorderSaveToConfig()` in `init.c`); CLI `fault` / `fault clear` / `fault test <name>`,
decoded with `support/scripts/decodeFault.py`. User steps: `docs/FaultRecorder.md`. Keep the motor stop path
(`stopMotors()` -> `motorWriteAll()` -> DShot driver) unchanged, and don't use `micros()`-based waits in it:
`micros()` doesn't advance in a fault handler. If `faultRecord_t` changes, bump the PG version.
A stored record blocks arming (`faultRecorderBlocksArming()`, latched at boot, `ARMING_DISABLED_FAULT_RECORD`
on bit 16, upstream's unused `MSP`; checked in `updateArmingStatus()`, `tryArm()` and by the throw through
`doNotTolerateDuringThrow`). Only `fault clear` (prints the record first) + `save`, or a full chip erase, clear it:
`resetConfig()` skips `PG_FAULT_LOG`. A new PG version for it would drop stored records and unblock arming, so
`faultRecord_t`'s size is asserted.
NULL-read guard (H7): DWT comparator 0 watches data reads of 0x0-0xff (reads there don't fault: ITCM).
`DebugMon_Handler()` records the first one per boot as a `faultRecord_t` with `FAULT_FLAG_NULL_READ` (vector 12),
sets `armingBlocked` and returns: no motor stop, no reset. `faultRecorderUpdate()` (`taskMain`) saves it when
disarmed and not in the CLI. ITCM code starts at 0x0 (`uartIrqHandler`): code at 0x0-0xff must not read its own
bytes there (a literal pool or tbb/tbh table is a data read), else every call is a NULL read. Off if `C_DEBUGEN` was set at boot (a watchpoint
would halt the core). Don't use DWT comparator 0 or `DebugMon` for anything else.

## Adding or modifying a blackbox log signal

Logged signals (per-loop fields, as opposed to header values) are defined only in
`src/main/blackbox/blackbox.c`, but each one appears in **five places**. All five
must agree in order, count, type and condition. A mismatch does not fail to
compile; it silently corrupts the log, because the decoder expects one field per
table row, in table order. Example: `d` (`indiRun.d`) next to `u` under
`CONDITION(INDI)`. To add a signal, grep for a sibling (e.g. `u_state`) and copy
each of its occurrences.

1. **Field definition table `blackboxMainFields[]`**: add one row per array
   element, with the index as the second column:
   ```c
   {"d", 0, SIGNED, .Ipredict = PREDICT(0), .Iencode = ENCODING(SIGNED_VB), .Ppredict = PREDICT(PREVIOUS), .Pencode = ENCODING(TAG8_8SVB), CONDITION(INDI)},
   ```
   - The position in the table defines the order in the log. Place the rows
     where the writes happen in steps 3 and 4.
   - `SIGNED`/`UNSIGNED` must match the struct type, and so must the
     `SIGNED_VB`/`UNSIGNED_VB` I-encoding.
   - P-frames usually use `PREDICT(PREVIOUS)` (delta to the last frame).
     `.Pencode` must match the writer used in step 4: `SIGNED_VB` for
     `blackboxWriteSigned16VBArray`/`blackboxWriteSignedVB`, `TAG8_8SVB` for
     `blackboxWriteTag8_8SVB` (at most 8 values per call; the field group
     must be contiguous in the table).
   - `CONDITION(...)` controls when the field is logged (e.g. `INDI`, `ALWAYS`).
     The same condition must guard the writes in steps 3 and 4.
   - Rows for `MAXU`-sized arrays are hardcoded as 8 rows (assumes
     `MAX_SUPPORTED_MOTORS == 8`).
2. **Frame struct `blackboxMainState_t`**: add the storage field, inside the
   same `#ifdef` (e.g. `USE_INDI`). Use an integer type (`int16_t`, `uint16_t`,
   `int32_t`).
3. **I-frame writer `writeIntraframe()`**: write the absolute value inside the
   matching `if (testBlackboxCondition(CONDITION(...)))` block, e.g.
   `blackboxWriteSigned16VBArray(blackboxCurrent->d, MAXU);`.
4. **P-frame writer `writeInterframe()`**: write the delta at the same relative
   position, e.g. `arraySubInt16(deltas16, current, last, n)`, then copy into
   `deltas[]` (int32) and call `blackboxWriteTag8_8SVB(deltas, n)`.
5. **Fill function `loadMainState()`**: convert the float source to the
   integer field with a fixed scale, e.g.
   `blackboxCurrent->d[i] = lrintf(indiRun.d[i] * UNIT_FLOAT_TO_SIGNED16VB);`.
   Common scales: `UNIT_FLOAT_TO_SIGNED16VB` for [-1, 1] values, `*100` for
   N/kg to cm/s², `blackboxHighResolutionScale` for deg/s. Choose a scale that
   keeps the value inside the int16 range.

Then update the Python decoder
(`support/LogAnalysis/indiflight_log_tools/indiflight_log_tools/indiflight_log_importer.py`):
add an unscaling rule for the new column (the `col.startswith(...)` chain).
Watch out for prefix clashes (`d[` vs `dv`, `u[` vs `u_state`). If the column
should end up in the exported time series, add it to `timeseries` as well.

To **modify** a signal, change all five places together. Removing or reordering
rows changes the log format for every field after it.

Header values (constant per log, e.g. settings) are a separate mechanism: a single
`BLACKBOX_PRINT_HEADER_LINE(name, fmt, value)` in `blackboxWriteSysinfo()`.

## Adding or modifying a flight mode (RC mode box)

A flight mode is a switch ("box", `boxId_e`) plus a flag (`flightModeFlags_e`).
Example: `BOXWAYPOINTS` / `WAYPOINT_MODE`, which sits on top of `BOXPOSCTL` /
`POSITION_MODE`. Grep for a sibling (e.g. `BOXPOSCTL`, `POSITION_MODE`) and
copy each occurrence.

1. **`src/main/fc/rc_modes.h`**: add the box to `boxId_e` in the flight mode
   block (before `BOXID_FLIGHTMODE_LAST`, update it if you append at the end).
   - Mode switch assignments are stored in EEPROM by `boxId_e` index. Inserting,
     removing or reusing a slot remaps users' switches, so **bump the PG version**
     of `modeActivationConditions` in `src/main/fc/rc_modes.c` (users' `aux`
     settings then reset; mention this to the user).
2. **`src/main/fc/runtime_config.h`**: add the flag to `flightModeFlags_e` (one
   bit) and map the box to it in `BOXID_TO_FLIGHT_MODE_MAP_INITIALIZER`. A
   static assert checks that the map has `BOXID_FLIGHTMODE_LAST + 1` entries.
3. **`src/main/msp/msp_box.c`**: add `{ .boxId, .boxName, .permanentId }` to
   `boxes[]` and enable it with `BME(...)` in `initActiveBoxIds()` under the
   matching `#ifdef`.
   - `permanentId` is what the configurator and CLI `aux` lines use. Use a
     new, unused id; never reuse the id of a removed box (old `diff` files would
     silently map to the new mode).
4. **`src/main/fc/core.c`**, `processRxModes()`
   (near `BOXPOSCTL`): set/clear the flag from `IS_RC_MODE_ACTIVE(BOX...)` with
   `ENABLE_FLIGHT_MODE`/`DISABLE_FLIGHT_MODE`. Modes that depend on another mode
   (e.g. `WAYPOINT_MODE` needs `POSITION_MODE`) are gated here, so code
   elsewhere can test `FLIGHT_MODE(POSITION_MODE)` alone.
5. **Users of the flag**: `FLIGHT_MODE(...)` checks in e.g. `flight/pos_ctl.c`,
   `flight/indi.c`, `flight/ekf.c` (`ekf_should_use`), `flight/throw.c`
   (`autoMode`).
6. **Tooling**: `src/utils/indiflight_mockup_interface.py` (`flightModeFlags`
   bits) and the `modeToText()` box names in
   `support/LogAnalysis/indiflight_log_tools/indiflight_log_tools/indiflight_log_importer.py`.
   The blackbox `flightModeFlags` field logs the *box* (switch) states
   (`rcModeActivationMask`, `boxId_e` bit order), not `flightModeFlags_e`.

Exception: `BOXTRAJECTORY` / `TRAJECTORY_MODE` (bit 18) is appended at the end of
`boxId_e`, not in the flight mode block, so no box index shifted (no PG bump, old
`aux` settings, blackbox box bits and the mockup's `boxId` stay valid). It is not in
`BOXID_TO_FLIGHT_MODE_MAP_INITIALIZER`; `getBoxIdState()` reports the flag. The
blackbox box field only holds the first 32 boxes, so its switch state is not logged.

Waypoint mode specifics: the plan is the `positionWaypoints[]` table in
`flight/pos_ctl.c`, or `positionWaypointsLong[]` (legs (-5,-5) to (+5,+5), fast
legs at 5 m/s) with `position_waypoint_plan = 1`, or `positionWaypointsAero[]` (35 m absolute altitude,
long legs, never turned into the wind; also started by an applied companion model, see ext_model)
with `2`; latched when a plan starts (`positionWaypointPlans[]` holds each plan's count and flags). The SIL flies the aero plan alone (no spin, no companion) with
`windSpinTailsitterSim.py --aero-plan` (fails if it flies more than 250 m away or above 60 m). To compare with the SIL of tag `valkenburg-2026-10-30` (DF, ground start, no throw), use `simpleTailsitterSim.py --aero-plan [--old-lift]`: see `support/simulation/tagWaypointRepro.md`. The plan
is relative: when a new plan starts (not resumed), its first waypoint is put at the
current position and altitude (`waypointOrigin`, latched in the first loop that is armed
and not holding idle before a throw), the others keep their offset to it; the into-wind
turn (`position_waypoints_into_wind`) turns the plan about that point and is latched at
the same moment. `position_velocity_ramp` (cm/s², 0 = off) rate-limits the velocity setpoint of the position loop (`posRampVelSp()` in `posGetAccSpNed()`), so a new leg does not step the acceleration setpoint; slowing down is not limited, and the ramp restarts from the velocity estimate after the tracker or a gap. `position_turn_min_speed` (cm/s, 0 = off, `posTurnKeepSpeed()` in `posGetVelSpNedFromPosSp()`): above this ground speed a change of course is flown as a turn at the current speed (lateral setpoint only), and the craft slows down only once the course error is below 30 deg, or as far as needed for its turn circle (assumed at half of the active horizontal acceleration limit, `position_max_horizontal_accel` or with DF `position_df_max_horizontal_accel`) to reach the setpoint; after 270 deg of turning towards the same setpoint (orbiting) it falls back to plain velocity control. Ground speed, not airspeed. Edge handling (start at the first waypoint, resume, arrest
motion on switch-off, auto-off when finished) is in `updateWaypointMode()`.
`core.c` only enables `WAYPOINT_MODE` on the rising edge of
`BOXWAYPOINTS && POSITION_MODE`, so the auto-off sticks until the switch is cycled.
Stick takeover (`position_stick_takeover`, default 1, off in the DarkO TTH profiles) is
blocked in waypoint mode and during the trajectory sequence.

Trajectory mode (`BOXTRAJECTORY`, `TRAJECTORY_MODE`, `USE_TRAJECTORY_TRACKER`) is the spin
of the wind simulations as a switch: `updateTrajectoryMode()` in `pos_ctl.c` starts the
tracker's spin mode at the current position and heading (resets the wind estimator),
`TRAJECTORY_SPIN_REVS` (2) turns at `TRAJECTORY_SPIN_RATE` (10 s per turn) positive, the
same back negative, then stops the tracker (hold at its origin) and switches the flag off.
Switch off: stop and hold. `core.c` handles the edges like `WAYPOINT_MODE` (the waypoint
switch has precedence). The sequence only starts once the flag has been on for
`TRAJECTORY_ENGAGE_DELAY_US` (0.5 s) while armed and not holding idle, and the flag has
to come on while flying; until then nothing is changed (tracker, setpoint, wind estimate,
`tt_active`), so a 3-way selector OFF / TRAJECTORY / WAYPOINT (DarkO TTH profiles) can
pass through it. The flag itself is not in `fc_phase`. MOCKUP doesn't run
`processRxModes()`, so the SIL sets the flag directly:
`windSpinTailsitterSim.py --trajectory-mode [--trajectory-off-after S] --switch-transients`.

## Adding a serial peripheral driver (e.g. Feetech servos, T4 board)

Example: `USE_SERVOS_FEETECH` (`io/feetech.c`), modelled on `USE_ACTUATORS_T4`
(`io/t4.c`). A driver that owns a UART is enabled by a compile flag and is
bound to a port by a serial function bit. Grep for a sibling (e.g.
`FUNCTION_SERVOS_FEETECH`, `USE_SERVOS_FEETECH`) and copy each occurrence.

1. **`src/main/io/serial.h`**: add a bit to `serialPortFunction_e`
   (`FUNCTION_SERVOS_FEETECH = (1 << 22)`). The bit index is stored in
   `serial` CLI lines and used by the configurator, so never renumber or reuse
   one. `functionMask` is `uint32_t`, so bits up to 31 are fine for CLI and
   MSP2 (the legacy MSP `MSP_CF_SERIAL_CONFIG` only carries 16 bits). Only add
   it to `ALL_FUNCTIONS_SHARABLE_WITH_MSP` / `TELEMETRY_*_MASK` in
   `io/serial.c` if the port can really be shared.
2. **Driver files** in `src/main/io/`: `<name>.c` (wrapped in
   `#if defined(USE_<FLAG>)`, with `#error` checks for required flags),
   `<name>.h` (public API), and for a protocol `<name>_protocol.h` holding
   only instruction/register/frame defines. API pattern:
   `init<Name>()` (looks up `findSerialPortConfig(FUNCTION_...)`),
   `configure<Name>Port()` (`openSerialPort(...)`), `free<Name>Port()`,
   and loop functions that return early when the port is `NULL`.
   Half-duplex buses use
   `SERIAL_BIDIR | SERIAL_BIDIR_PP | SERIAL_BIDIR_NOPULL`; the receiver then
   sees an echo of every frame it sends, so the parser must reject it.
3. **`make/source.mk`**: add `io/<name>.c` next to `io/t4.c`. It appears in
   **two** lists (the common sources and the speed-optimised list). A file
   that is missing here is silently never compiled.
4. **`src/main/fc/init.c`**: call `init...()` and `configure...Port()` under
   the flag, next to `initActuatorsT4()`.
5. **`src/main/fc/core.c`**, `subTaskInnerLoopApplyToActuators()`: call the
   receive/send functions under the flag, inside the non-`HIL_BUILD` branch
   next to the T4 block. `currentTimeUs` is in scope; time-slice inside the
   driver (`cmpTimeUs`) instead of counting loop iterations.
6. **Servo interface** (`flight/servos.h`): drivers read commands from
   `servo_normalized[]` (±1, zeroed by `core.c` when disarmed) and write
   measured angles to `servo_feedback[]` in centidegrees, where 10000 cdeg =
   normalized 1 (`core.c` computes `servo_normalized_feedback = servo_feedback * 1e-4`,
   used by INDI and the learner). Only one driver may fill `servo_feedback[]`;
   `feetech.c` `#error`s if `USE_ACTUATORS_T4` is also set.
   `USE_SERVO_FEEDBACK` (defined in `servos.h` when any such driver is
   enabled) guards the `servo_feedback` blackbox fields; add new drivers to
   that `#if`. Blackbox logs 4 feedback fields regardless of the driver's
   servo count.
7. **Configurator** (separate repo
   [tudelft/indiflight-configurator](https://github.com/tudelft/indiflight-configurator),
   not part of this repo): add the function to `src/js/msp/MSPHelper.js`
   (`SERIALPORT_FUNCTIONS`, value = bit index), `src/js/tabs/ports.js`
   (`functionRules`, `groups` decides the dropdown) and
   `locales/en/messages.json` (`portsFunction_<NAME>`).
8. **`configs/profiles/*.txt`**: list the flag (commented `## #define ...`
   if off) next to `USE_ACTUATORS_T4`, and the `serial <port> <mask> ...`
   line uses the bit value (`4194304` for Feetech).

Compile check: add `-DUSE_SERVOS -DUSE_SERVOS_FEETECH` (or
`-DUSE_ACTUATORS_T4`) to `EXTRA_FLAGS`; `make/local_.mk` doesn't enable
either.

### Feetech STS specifics (`io/feetech.c`)

- 1 Mbaud, frames `FF FF ID LEN INSTR PARAMS... CHK`, `LEN = params + 2`,
  `CHK = ~sum(ID..last param)`. Registers are little-endian.
- Servo `i` has bus ID `i + 1` and maps to `servo_normalized[i]` /
  `servo_feedback[i]`. `FEETECH_SERVO_COUNT` (in `feetech.h`) sets how many.
- One frame per 1 ms slot, rotating write-goal(servo 1), read(servo 1),
  write(servo 2), read(servo 2), ... so each servo updates at
  `1000 / (2 * FEETECH_SERVO_COUNT)` Hz.
- Telemetry is a READ of 8 registers from `PRESENT_POSITION_L` (position,
  speed, load, voltage, temperature), reply `LEN == 10`. The parser accepts
  only that length, which also rejects the half-duplex echoes of our own
  READ (`LEN 4`) and WRITE (`LEN 9`) and the WRITE status replies (`LEN 2`).
  If you change the request size or the write frame, make sure these lengths
  stay distinct.
- Position, speed and load are sign-magnitude (sign bit 15, 15 and 10).
- Command scaling: normalized ±1 = ±100 deg; 4096 steps/rev, centre 2048.

## Learner, prober, catapult and throw-to-arm state machines

`runCatapultStateMachine()` and `runLearningQueryStateMachine()` run every inner
loop from `getSetpoints()` (`flight/indi.c`); the throw state machine runs in
its own task (`updateThrowFallStateMachine()`, `flight/throw.c`).

- **Learner query** (`flight/learner.c`): `IDLE -> WAITING_FOR_LAUNCH -> DELAY
  -> ACTIVE -> DONE`. `DONE` is final: a new query needs LEARNER_MODE switched
  off and on again. LEARNER_MODE off is the only way back to `IDLE`; it also
  resets the prober (`resetProber()`), the board misalignment and the hover
  rotation. While the query drives the actuators (`learnerQueryIsActive()`),
  INDI is bypassed and `d` is the prober output (`getMotorCommands`), except
  while the catapult launches: the catapult has precedence.
- **Board misalignment** (`learner_*_misalignment`, for simulation tests): applied
  once after the catapult launch, before the query starts, kept for the whole
  flight; undone on LEARNER_MODE off or when the catapult sequence restarts
  (`catapultState` back to `IDLE`/`WAITING_FOR_ARM`). Skipped if the configured
  board alignment is not 0 0 0.
- **Prober** (`flight/learning_prober.c`): `initProber()` at launch, excitation at
  most `PROBER_SAFETY_TIME_MAX` (1 s) plus the pre/post delays.
- **Learned profiles**: with `learner_apply_indi_profile`, the learned INDI
  profile is made active while learning and only its parameters are refreshed
  (`initIndiRuntimeParameters()`). Filters are re-tuned once when learning
  stops (`initIndiRuntime()`). `initIndiRuntime()` keeps all filter and runtime
  states while armed, so profile changes in flight do not reset the sync filters.
- **Effectiveness RLS layout**: only the motors selected by `learner_act_mask`,
  packed. Motor `m` (the m-th selected motor, not the actuator index) is `x[m]`
  of the spf RLS and `x[1 + m]`, `x[1 + numMotors + m]` of the rotation RLS
  (`x[0]` is the inertia term). Init, regressors, read-back and blackbox all use
  this.
- **Forgetting factor** `learner_rls_lambda` (modular_drone semantics): `> 0`
  fixed, `* 1e-6`; `0` the bandwidth equation of modular_drone (about 0.995 in a
  query). Only `learner_use_fortescue = 1` with `learner_rls_lambda = 0` gives the
  tailsitter behaviour (no forgetting while probing, fortescue after). Until
  2026-11 `0` meant "no forgetting" for the tailsitter profiles; they now say
  `1000000`.
- **Idle before throw** (`throw_to_arm_idle_before_throw`): `throwHoldsIdle()`
  latches on the arming edge with the throw-to-arm switch on and releases at
  `THROWN` or disarm. While held, no controller output reaches the actuators
  (`core.c` overrides motors and servos after the controllers and again after
  lead-lag/disturbance injection; INDI is bypassed). Only the learner's servo
  identification may move servos. Position control does not latch its
  no-setpoint descend mode and keeps its I-terms at 0 while held.
- **Servo state for INDI**: measured `servo_feedback` (centidegrees, normalized
  +-1 = +-100 deg) when `SERVO_FEEDBACK_AVAILABLE` (T4, Feetech, HIL, MOCKUP),
  otherwise the command `servo_normalized`. TODO: the feedback is not
  time-aligned with the command, and the 100 deg scale is hardcoded in several
  places (drivers, `indi.c` tailsitter path, learner, prober).

Regression check in simulation (a few seconds per scenario):

```sh
make TARGET=MOCKUP PROFILE=CineRat YES=y
python support/simulation/stateMachineSim.py obj/main/indiflight_MOCKUP.so configs/profiles/CineRat.txt all
```

The MOCKUP sets flight modes directly and does not run `processRxModes()`, so
the LEARNER_MODE-off switch back to INDI profile 0 (`core.c`) is not covered.
CLAPACK's `slamch`/`dlamch` are replaced by `common/lapack_lamch.c`: the f2c
versions loop forever with `-ffast-math` (MOCKUP uses `-Ofast`), which hung the
simulation at the first hover-attitude QR.

## Building

- Run `make STM32H743 YES=y -j16` as the basic compile check (`YES=y` skips the
  dirty-tree prompt). Output goes to `obj/`.
- The bare `STM32H743` target defines no gyro/acc and none of the indiflight
  features (`USE_EKF`, `USE_LOCAL_POSITION`, `USE_BARO`, ...), so it fails in
  `gyro_init.c`/`acceleration_init.c` and doesn't compile most indiflight code.
  To compile with the features enabled, pass the flags from `make/local_.mk`:
  ```sh
  FLAGS=$(make -s -f make/local_.mk -f <(printf 'p:\n\t@echo $(EXTRA_FLAGS)\n') p)
  make STM32H743 YES=y -j16 EXTRA_FLAGS="$FLAGS"
  ```
- The SITL target currently fails in unrelated driver code (`atomic.h`,
  `dshot_dpwm.c`), so don't use it as a compile check.

The configurator lives in a separate repo (`tudelft/indiflight-configurator`, branch `indi-web`). It has its own `AGENTS.md`.

## Building with a board config

```sh
make BOARD=MTKS-H743 YES=y          # board configs are in configs/boards/*.txt
```

`YES=y` skips the "uncommitted changes" prompt. Bare MCU targets such as `make STM32H743` don't build,
because they define no sensors. Use a `BOARD=`.

## Adding an MSP command

**Pick a code.** Indiflight-specific commands are MSPv2 codes in the `0x40xx` range, defined in
`src/main/msp/msp_protocol_v2_indiflight.h`. Upstream Betaflight uses `0x30xx`
(`msp_protocol_v2_betaflight.h`). Don't reuse or renumber a code, because released configurators depend on it.
Codes above 255 are sent as MSPv2 automatically, on both sides.

**Handle it in `src/main/msp/msp.c`.** `mspFcProcessCommand()` tries these handlers in order:

| Function | Use for |
|---|---|
| `mspCommonProcessOutCommand()` / `mspProcessOutCommand()` | Replies that don't need any request payload |
| `mspFcProcessOutCommandWithArg()` | Replies that read a request payload (`src`) and write a reply (`dst`) |
| `mspProcessInCommand()` / `mspCommonProcessInCommand()` | "Set" commands with no reply data |

- **Unknown or failed commands:** returning `MSP_RESULT_ERROR`, or falling through as unknown, sends an MSP error reply (direction `!`). The configurator treats that as "not supported". For anything that can fail at runtime, put a status byte first in the reply instead, so the client can tell what went wrong.
- **Sizes:** use `sbufBytesRemaining()` on both buffers, because the reply buffer size depends on the transport. `MSP_PORT_OUTBUF_SIZE` (see `msp_serial.h`) is 4112 bytes on targets with flash or SD logging, and 400 bytes otherwise. Requests are at most `MSP_PORT_INBUF_SIZE` (192 bytes).
- **Larger features:** put the logic in their own module and keep only a `case` in `msp.c`, guarded by a feature macro. See `blackbox/blackbox_download.c` and `USE_MSP_LOG_DOWNLOAD` in `target/common_post.h`.
- **Payload format:** document it next to the code. All integers are little-endian (`sbufWriteU16/U32`).

**Update the configurator.** Add the code to `src/js/msp/MSPCodes.js`, using the same name as the firmware.
Put the encode/decode in `src/js/msp/MSPHelper.js`, or in a pure module it imports so the code can be
unit-tested. Call it only from a store or composable, never from a component.

**Version.** Bump `API_VERSION_MINOR` in `msp_protocol.h` only when releasing. Detect new commands by their
reply, not by the API version.

## Unit tests

The tests are in `src/test/unit/*_unittest.cc`, use googletest, and are built by `src/test/Makefile`.

- **Adding a test:** any new `foo_unittest.cc` is picked up automatically. Declare what it compiles in the Makefile:

  ```make
  foo_unittest_SRC := \
          $(USER_DIR)/path/to/foo.c \
          $(USER_DIR)/common/streambuf.c
  foo_unittest_DEFINES := \
          USE_SOMETHING=
  ```

- **Headers:** only the listed sources are compiled, against `src/test/unit/platform.h` and `target.h`. `common_pre.h` and `common_post.h` are *not* included, so feature macros must be set in `_DEFINES`.
- **Stubs:** everything else the code calls has to be stubbed in the test file, inside `extern "C"`. For parameter groups, define the `xxx_System` variable (e.g. `blackboxConfig_t blackboxConfig_System;`).
- **Running:** `make test` (or `test-all`, as CI runs it with `EXTRA_FLAGS=-Werror`) from the repo root. A single test is `make -C src/test test_foo_unittest`. The binary ends up in `obj/test/foo_unittest/`, and accepts `--gtest_filter=...`.
- **Compiler:** the Makefile requires clang 7–14 (the newer `clang` 18 is rejected). On a machine with clang-14 and the GCC 13 C++ headers:

  ```sh
  make -C src/test CC=clang-14 \
    CXX="clang++-14 -isystem /usr/include/c++/13 -isystem /usr/include/x86_64-linux-gnu/c++/13 -L<dir>" \
    test_foo_unittest
  ```

  `<dir>` must contain a `libBlocksRuntime.a`. An empty one is enough if the tests don't use blocks: `ar rcs libBlocksRuntime.a empty.o`.
  If the link fails with `cannot find -lstdc++`, also add `-L/usr/lib/gcc/x86_64-linux-gnu/13`.
- **Known failures on this branch:** `blackbox_unittest` and `cli_unittest` currently don't build, because `solveActiveSet.h` is not on the include path.
- **What makes a useful test:** see `blackbox_download_unittest.cc` for a test that replaces a driver with an adversarial fake. Its fake asyncfatfs randomly delays, splits and stalls operations, and the test checks the module's invariants, such as that no file handles leak and the working directory is restored.

## Blackbox log transfer over MSP (brief)

Implemented in `src/main/blackbox/blackbox_download.c`. The wire format is documented in `blackbox_download.h`.
The configurator side is the "Log Download" tab.

The commands are `MSP2_INDI_BLACKBOX_LOG_LIST/READ/CLOSE/ERASE_ALL` (`0x4006`–`0x4009`). Every reply starts with
a status byte.

- **Where logs come from:** the configured blackbox device. If that is neither flash nor SD, the SD card is used if one is inserted, otherwise the flash.
  - SD card: the files in `/logs`.
  - Flash: logs are stored back to back. They are found by scanning for the blackbox header line, in steps of about 250 ms (status `IN_PROGRESS` with a percentage until done), and are named `LOG00001.BFL`, ….
- **Reading:** a READ returns a chunk at a given offset, in the same layout as `MSP_DATAFLASH_READ`, optionally Huffman-compressed.
  - The SD file stays open between requests, so sequential reads don't seek.
  - asyncfatfs is asynchronous, so the handlers poll it themselves, for at most 250 ms per request.
- **Safety:** requests are refused while armed or while blackbox is logging. Blackbox always wins:
  - Before starting a log it calls `blackboxDownloadReleaseForLogging()`, which releases the card without blocking.
  - The card is also released after 2 s without requests.
  - While a download holds the card, the working directory is `/logs`. It is restored to the root afterwards, so blackbox still finds `/logs`.
- **Erase all:**
  - Flash: a chip erase.
  - SD card: deletes the files in `/logs` (only while the client keeps polling), then calls `afatfs_rebuildFreeFile()`. Without that, deleted files' space never returns to `FREESPAC.E`, the contiguous region new logs are allocated from.
- **Integrity:** each MSP frame has a CRC8, and the client re-requests a chunk on a CRC error, a wrong offset or a timeout. There is no whole-file checksum; the client only compares the received size with the listed size.
