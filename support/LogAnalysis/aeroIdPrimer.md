# aero_id primer: moment model from an indoor flight (2026-12-14/15)

`aero_id --prime FILE` (`support/companion/aero_id/aero_id/prime.py`) puts a flight with known zero wind
into the fit of an outdoor flight. Why, what it changes, and how it was checked. The plan for the
first outdoor flight with it is at the end.

## Why

The moment rows of the outdoor fits had low R² (flight 2 of 2026-12-03: Mx 0.26, My 0.21, Mz 0.08), and the
fitted control terms were implausibly small:

| | roll arm Mx_w2 / Fz_w2 (m) | My_w2d | Mz_w2d |
|---|---|---|---|
| outdoor flight 2 alone | 0.07 / 0.05 | −0.25e-8 / −0.40e-8 | −0.79e-8 / +0.96e-8 |
| INDI profile (I·Clw / m·Czw, I·Cmd, I·Cnd) | 0.106 | −3.0e-8 | ∓9.0e-8 |
| SIL craft | 0.107 | −1.8e-8 | ∓6.0e-8 |

Thrust per rotor (Fz_w2) agrees between all of them, so the arm cannot halve outdoors. Likely cause: closed
loop. The controller answers gust moments with the actuators, so the actuation is correlated with the
unmodelled disturbance and least squares shrinks the control terms. The learner's prober, and stick inputs,
excite the actuators independently of the disturbances.

## What the primer does

- Its samples are filtered and labelled like the flight's. `--prime-phases auto` takes probing and recovery
  if the log has them, else all flight samples (a hover flown by hand is all `launch`). The airspeed is
  taken as the ground speed (no wind indoors).
- `--prime-mode fix` (default): fit the primer alone, then fix its 34 moment actuation terms in the
  flight's fit. These are the rotor w² and w²·d terms, servo rate and acceleration, rotor acceleration and
  gyroscopic terms, and so d0. The flight's own samples fit the rest: forces, IMU offset, Phi, Ce_m, Ce_n,
  wind and phi. `joint` puts the primer samples into the flight's fit instead. In the SIL their high body
  rates (throw recovery) then pulled phi from 0.32 to 0.19 and the wind by 5 %, so `fix` is the default.
- aero_id prints the key control terms of the primer fit with their relative std, and warns above 3 %.
  It writes a `"kind": "primer"` line to `--out` at startup, and a `primer` record in every fit line.
- `--prime-save NPZ` stores the filtered samples. The companion has no indiflight_log_tools, so it reads
  the primer from that .npz.

## A bug found on the way: derivatives over the logged time step

With the primer's terms fixed, the model showed one-sample spikes. The blackbox rows are not evenly
spaced: on the DarkO 2, the median step is 4.48 ms and 3 % of the steps are about 1.2 ms. The 10 Hz
Butterworth uses fixed coefficients for the median rate, but the derivative divided by the logged step.
That gave spikes of 4× in the rates and up to 16× in the servo acceleration, in the regressors and in the
target (I·Ω̇) alike. Fixed in `filters.py`: the derivatives use the nominal step 1/fs (commit 9ac144eac).
The SIL logs have a constant 4 ms step, so the SIL never showed it. `indiflight_log_tools`' `Signal.dot()`
still divides by the logged step.

My R² of flight 2 with the LOG00050 primer: −3.9 before the fix, −0.57 after.

## Results: flight 2 (2026-12-03) with each primer

Primers: LOG00050_manualSysId (2026-12-14, indoor hover flown by hand with stick excitation, closed loop)
and LOG00052_TTH (2026-12-14, indoor launch with the learner's prober). Same craft (DarkO 2), no wind.
Moment R² is given as Mx / My / Mz.

| primer (samples) | its own moment R² | d0 (deg) | My_w2d (e-8) | Mz_w2d (e-8) | roll arm (m) | flight 2 moment R² | wind (m/s) |
|---|---|---|---|---|---|---|---|
| none | – | −39.2 / −13.2 | −0.25 / −0.40 | −0.79 / +0.96 | 0.07 / 0.05 | 0.26 / 0.21 / 0.08 | 5.31 |
| LOG00050 (9,278 launch) | 0.80 / 0.36 / 0.38 | −30.5 / −15.5 | −1.36 / −1.64 | −5.8 / +7.2 | 0.14 / 0.12 | −0.01 / −0.57 / −0.53 | 5.54 |
| LOG00052 (101 probing, 6,203 recovery) | 0.91 / 0.78 / 0.74 | −22.4 / −22.5 | −2.66 / −2.34 | −10.6 / +7.4 | about 0.16 | −0.19 / −2.47 / −1.07 | 5.53 |
| both | 0.86 / 0.57 / 0.55 | −31.7 / −14.8 | −1.94 / −2.28 | −7.8 / +7.7 | – | −0.03 / −1.58 / −0.78 | 5.55 |

- **LOG00052 is the best determined primer.** Its own moment fit is the best, its pitch elevon term is
  close to the INDI profile's, and its d0 is the same for both elevons and matches the hover trim (about
  −22°). Every flight-only fit split d0 unevenly instead (w² and w²·d are correlated, −0.7 to −0.8). The
  prober itself is short (101 samples); almost all the information is in the recovery.
- **LOG00050 (closed loop, by hand) is weaker.** It lands between the outdoor fit and LOG00052, and
  combined with LOG00052 it brings the uneven d0 split back.
- **Flight 2's moment R² gets more negative the stronger the primer's effectiveness.** This fits gusts:
  with correct control terms, the model's control moments meet the gust moments they cancel in the
  residual, so R² rewards the shrunk terms. It also fits a primer that does not transfer. Not settled.
- **Between the two indoor logs the terms partly transfer.** LOG00052's terms fixed on LOG00050:
  0.73 / 0.12 / 0.17. LOG00050's terms fixed on LOG00052: 0.89 / 0.53 / 0.22. Both stay positive, unlike on
  flight 2. Mz transfers worst.
- **The servo and rotor dynamic terms (dd, ddd, wdot, gyroscopic) change sign** between primer and
  flight. There is no independent reference for them.
- **The freestream terms are not identified from hover, spin and the 12 m legs.** Ce_m and Ce_n come out
  with the sign opposite to w²·d (ratios −42,000 and −70,000 with LOG00052). The FC rejects them
  (`extModelElevonRatios()`, 100 to 50,000) and keeps `indi_tails_freestream`.

Commands (from `support/companion/aero_id`; F2 = the logbook BFL of log 4897, flight 59517):

```sh
D=/mnt/data/WorkData/BlackboxLogs/2026-12-14
python -m aero_id --log $F2                                         # none
python -m aero_id --log $F2 --prime $D/LOG00050_manualSysId.BFL
python -m aero_id --log $F2 --prime $D/LOG00052_TTH.BFL --plots show
python -m aero_id --log $F2 --prime $D/LOG00050_manualSysId.BFL --prime $D/LOG00052_TTH.BFL
python -m aero_id --log $D/LOG00050_manualSysId.BFL --phases all --wind 0 0 --prime $D/LOG00052_TTH.BFL   # transfer
```

## SIL checks

All with the MOCKUP of the current branch, DarkO_TTH_Opti with `--set position_turn_min_speed=0`. Apart
from the EKF/GPS settings, that is the only flight setting where DarkO_TTH_GPS_BBStream differs. The GPS
profile itself does not take off in the SIL (no GPS). Ground takeoff, spin, 12 m waypoints, wind 3 m/s;
primer: a throw with the prober at zero wind.

- **Primer mechanics.** The SIL primer recovers the sim craft's elevon terms within 1–2 % and d0 within
  0.01 rad. With `fix`, wind, phi and Cxu are as good as without a primer.
- **12 m legs with DF** (`position_attitude_mapping = DF`, as the profiles had until now): the craft fell
  from 5 m to 1.5 m at 100 s and onto the ground at 131 s, on the fast legs. The force fit was ruined
  (R² 0.4–0.7) and Clp came out negative, which the FC rejects. Cause: `position_df_phi = 4429`
  (Cxu 0.31 per 0.7 kg, about 3× the lift fitted outdoors), the soft DF gains (vertical 12/12) and 1600 cm/s²
  braking. With `position_turn_min_speed` 800 the same.
- **12 m legs with NDI** (as flight 2 of 2026-12-03): 3.9–5.4 m, no ground contact, the fit passes (Cxu
  −1.0 %, Czu −4.4 %, wind 2.985 m/s for 3.0). The fast legs reach only 5.4 m/s ground speed (DF: 10).
- **The whole sequence** (`--ext-model fits.jsonl --ext-model-after-waypoints 3 --set ext_model_mode=2`).
  The fit is uplinked 3 s after the 12 m plan, acked and applied 0.05 s after the first packet. The aero
  plan starts at once and finishes:

  | `ext_model_use_phi` | aero plan | highest | airspeed > 18 m/s | max airspeed |
  |---|---|---|---|---|
  | 1 (model Phi) | 37.6 s | 38.1 m | 12.9 s | 19.9 m/s |
  | 0 (profile Phi) | 45.0 s | 39.4 m | 12.4 s | 19.9 m/s |

- **The real fit through the SIL parser** (flight 2 with the LOG00052 primer, uplinked to the sim craft):
  the firmware bounds pass. It is acked and applied (status 3) 0.05 s after the first packet, and the aero plan finishes in 43.5 s: highest 37.5 m, 11.0 s above 18 m/s airspeed, max 20.2 m/s. That is despite its wind (5.5 m/s, flight 2's) not matching the simulated 3 m/s.
- **The SIL does not run `core.c` `processRxModes()`.** Re-enabling WAYPOINT_MODE for the aero plan is
  done in `pos_ctl.c` under `#ifdef MOCKUP` there. On the craft it is `core.c` (read, not tested): with
  the waypoint switch on and `posWaypointAeroPlanPending()`, WAYPOINT_MODE is enabled again.

The SIL sequence, `B` the checkout with the MOCKUP built (`make TARGET=MOCKUP PROFILE=DarkO_TTH_Opti`):

```sh
O=configs/profiles/DarkO_TTH_Opti.txt; SET="--set position_turn_min_speed=0 --set position_attitude_mapping=NDI"
python support/simulation/windSpinTailsitterSim.py --sil obj/main/indiflight_MOCKUP.so --sil-profile-txt $O \
    --throw --learn --spin-dirs none --hover-time 15 --wind 0 0 0 --no-vis --no-real-time $SET      # primer
(cd support/companion/aero_id && python -m aero_id --log PRIMER.BFL --wind 0 0 --prime PRIMER.BFL --prime-save primer_sil.npz --out /dev/null)
python support/companion/aero_id/sim_aero_id.py --winds "0,3,0" --out obj/seq --profile $O $SET \
    --sim-args="--hover-time 20" --aero-id-args="--prime primer_sil.npz"                             # flight 1, fit
python support/simulation/windSpinTailsitterSim.py --sil obj/main/indiflight_MOCKUP.so --sil-profile-txt $O \
    --hover-time 20 --no-vis --no-real-time --waypoints --wind 0 3 0 --waypoint-time 300 $SET \
    --ext-model obj/seq/w0_3_0/fits.jsonl --ext-model-after-waypoints 3 --set ext_model_mode=2     # sequence
```

## Outdoor flight with the primer

Sequence: manual takeoff, position hold, TRAJECTORY (spin, wind direction), WAYPOINT (12 m legs).
At the end of the plan the firmware switches WAYPOINT_MODE off. aero_id fits at that falling edge and
uplinks. The FC applies the model, flies DF from then on (`ext_model_switch_df`), and starts the aero plan:
at once if the waypoint switch is still on, else at its next rising edge.

**Profile (DarkO_TTH_GPS_BBStream), changed for this:**
- `ext_model_mode = 2` (was 0: the model would have been acked by nobody and applied nowhere);
- `position_attitude_mapping = NDI` in position profile 0 (was DF, see the SIL above). DF only after the uplink.

**Unchanged, but check them:**
- `ext_model_use_phi = 1` (DF uses the model's Phi; 0 uses `position_df_phi`, the old high-lift model);
- `ext_model_use_elevon = 1` (with the rejected Ce ratios: `indi_tails_freestream`, airspeed with the model's wind);
- `ext_model_waypoints = 1`, `ext_model_switch_df = 1`;
- `position_waypoint_plan = 0` (12 m legs), `position_waypoints_into_wind = 1`;
- no geofence (`geofence clear`): the aero plan flies about 135 m out, at 35 m (local NED);
- `position_turn_min_speed = 0`.

**Firmware:** build the current branch with `PROFILE=DarkO_TTH_GPS_BBStream`. Needs `USE_EXT_MODEL` and
uplink layout 3 (`EXT_MODEL_LAYOUT`, the same as `uplink.py`). The header of a log shows the firmware date.

**Wiring:** the uplink is the first one flown outdoors. It needs Pi TX → FC RX on the blackbox UART
(serial 0, 2 Mbaud), besides FC TX → Pi RX for the stream.

**Companion:**

```sh
# PC: make the primer (done: /mnt/data/WorkData/BlackboxLogs/2026-12-14/primer_52.npz) and copy it over
python -m aero_id --log LOG00052_TTH.BFL --wind 0 0 --prime LOG00052_TTH.BFL --prime-save primer_52.npz --out /dev/null
scp primer_52.npz pi@<pi>:~/
# Pi: redeploy aero_id first (primer, derivative fix, bench sender), then
cd ~/aero_id/build-aarch64-linux-gnu
./live.sh -d /dev/serial0 -b 2000000 -o ~/aero_id_logs -- --prime ~/primer_52.npz --uplink /dev/serial0
head -1 ~/aero_id_logs/<time>.fits.jsonl     # before takeoff: "kind": "primer", samples 6304, fixed 34, key_terms_ok true
```

Without `--uplink` nothing is sent. Start `live.sh` before arming: aero_id reads the stream only after
the primer fit, which takes a few seconds on the Pi.

**Bench test of the uplink** (props off). The FC takes a model disarmed too, and keeps it until the next
disarm. With `live.sh` recording and the craft armed:

```sh
python3 -m aero_id.uplink /dev/serial0 OLD.fits.jsonl --seconds 10   # the last final fit of an earlier run
```

Then `ext_model_id` / `ext_model_status` in the recorded log should show the fit id and 3 (applied).
16–18 means rejected: 17 is format, e.g. a firmware with an older layout.

**What to expect in flight:**
- Wind direction from the spin. The final fit at the end of the 12 m plan.
- Elevon freestream ratios rejected (wrong sign without fast forward flight), so the FC keeps 5491.
- Moment R² of the final fit probably negative with the primer (see above). Not a reason to abort; the
  uplinked model uses only Phi, K, wind and the elevon terms.
- After the uplink: DF with the model's Phi. In the SIL the aero plan reached 19.9 m/s airspeed.
