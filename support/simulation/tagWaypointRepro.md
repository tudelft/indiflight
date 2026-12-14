# Reproducing the waypoint SIL of tag valkenburg-2026-10-30

At the tag, `simpleTailsitterSim.py` armed on the ground (no throw, no learner) and flew the
hardcoded long-leg plan (35 m altitude, legs of about 200 m at 25 m/s, 3 m/s wind from the west)
with the DF mapping (Tal 2022, model Cxu 0.31 / 0.7 kg, Czw 0.0465 / 0.7 kg) and profile `DarkOOpti`.
That plan is now `positionWaypointsAero` (`position_waypoint_plan = 2`).

```sh
make TARGET=MOCKUP PROFILE=DarkO_TTH_Opti YES=y so
python support/simulation/simpleTailsitterSim.py --sil obj/main/indiflight_MOCKUP.so \
    --sil-profile-txt configs/profiles/DarkO_TTH_Opti.txt --no-vis --no-real-time --aero-plan --time 130 [--old-lift]
```

`--old-lift` gives the sim craft the x-z aero block of the tag (Cxu 0.311); without it the craft has
the outdoor fit (Cxu 0.0955). `--set NAME=VALUE` overrides profile settings (as in `windSpinTailsitterSim.py`).

## What changed since the tag

`DarkO_TTH_Opti` position profile 0 had `position_attitude_mapping = NDI`, `position_df_phi = 0` and
`position_max_horizontal_accel = 600`. The tag always used DF (with the model above, which is the
firmware default of `position_df_phi`) and 1200. Restoring those two settings restores the tag's
tracking. The rest of profile 0 (vertical P/D 50/50, downward acceleration limit 1000, now the DF one) is kept: it is
as good as the tag's 8/15 and 600 with the old lift, and better with the new one.

The speed and acceleration limits are now per mapping: `position_df_max_*` while DF is active,
`position_max_*` for NDI and INDI (`posLimits()`, `pos_ctl.c`). The DarkO TTH profiles have
position profile 0 on DF with the model of the tag and

| limit | NDI / INDI (`position_max_*`, as DarkO_TTH_GPS_BBStream on dev/return-path) | DF (`position_df_max_*`) |
|---|---|---|
| horizontal speed [cm/s] | 3500 | 3500 |
| horizontal acceleration [cm/s^2] | 600 | 1200 |
| upwards / downwards speed [cm/s] | 500 / 150 | 500 / 150 |
| upwards / downwards acceleration [cm/s^2] | 3000 / 600 | 3000 / 1000 |

Profile 2 (the learned one) keeps its mapping and NDI limits and gets the same DF limits, which
apply when the companion's model switches it to DF. The other profiles got DF limits equal to their
NDI ones, so nothing changes for them. The table below was flown before the split, with the single
set of limits given in each row; the TTH rows ("TTH now") are the DF limits above.

## Results

Fast legs (horizontal velocity setpoint above 15 m/s) of the aero plan, simpleTailsitterSim (0.7 kg,
TailsitterPhiFF), 3 m/s wind. Altitude error against the 35 m setpoint (-5 m is the start of the
first leg in the climb).

| firmware | sim lift | position profile 0 | loop [s] | mean / max ground speed [m/s] | altitude error RMS / max [m] |
|---|---|---|---|---|---|
| tag valkenburg-2026-10-30 | old | DarkOOpti | 41.7 | 12.7 / 17.3 | 0.8 / +1.7 |
| dev/return-path | old | tag's (DF, 1200, vertical 8/15, down 600) | 41.7 | 12.7 / 17.4 | 0.8 / +2.5 |
| dev/return-path-real-lift | old | tag's | 41.9 | 12.6 / 17.4 | 0.9 / +2.7 |
| dev/return-path-real-lift | old | TTH before this change (NDI, 600) | 96.6 | 5.2 / 9.1 | 3.8 / +6.9 |
| dev/return-path-real-lift | new | TTH before this change (NDI, 600) | 61.0 | 8.2 / 12.2 | 1.2 / +1.3 |
| dev/return-path-real-lift | new | TTH with DF, `df_phi` 0, 1200 | 39.7 | 13.2 / 20.9 | 1.2 / +0.5 (accSp z -4: sinks) |
| dev/return-path-real-lift | old | TTH with DF, `df_phi` 0, 1200 | 56.3 | 9.3 / 16.6 | 1.1 / +0.6 |
| dev/return-path-real-lift | old | **TTH now** | 42.9 | 12.4 / 17.5 | 0.6 / +0.4 |
| dev/return-path-real-lift | new | **TTH now** | 35.0 | 16.1 / 21.2 | 0.8 / +1.3 |
| dev/return-path | old | **TTH now** | 43.3 | 12.3 / 17.5 | 0.6 / +0.3 |
| dev/return-path | new | **TTH now** | 35.4 | 15.8 / 21.4 | 1.0 / +1.3 |
| dev/return-path-real-lift | new | TTH now, DF model of the new craft (1364,0,111,0,0,0,111,0,0) | 36.8 | 15.0 / 21.9 | 0.8 / +1.4 |
| dev/return-path-real-lift | new | TTH now, `position_max_horizontal_speed = 2000` | 37.4 | 14.8 / 18.0 | 0.6 / +1.1 |

DF needs an aero model: with `df_phi = 0` the incremental term alone leaves a steady vertical
acceleration error and the old-lift craft loses a third of its speed. The model of the tag works
for both lifts; a model fitted to the new craft is not better.

## windSpinTailsitterSim.py --aero-plan

Until this change `windSpinTailsitterSim.py` (0.564 kg) used `TailsitterPhi`, whose elevons have
only the prop wash. With the low drag of the new lift the thrust, and with it the elevon authority,
dropped at speed: the elevons saturated (u2/u3 at 0.4), DF asked for reverse thrust when braking,
and the craft ballooned 30 to 120 m in the turns, whatever the profile (DF with either model,
accelerations 600 to 1200, speed limits 17 to 25 m/s). All tailsitter sims now use
`TailsitterPhiFF` with `elevonFreestreamFromPropwash()` (`PyNDIflight/crafts.py`, the formula
`simpleTailsitterSim.py` had inline). With that and the TTH profile above:

| sim | lift | loop [s] | mean / max ground speed [m/s] | altitude error RMS / max [m] |
|---|---|---|---|---|
| windSpinTailsitterSim, `TailsitterPhiFF` | new | 35.1 | 15.9 / 21.5 | 1.1 / +2.5 |
| simpleTailsitterSim | new | 34.9 | 16.1 / 21.2 | 0.8 / +1.3 |
| simpleTailsitterSim | old | 42.8 | 12.4 / 17.5 | 0.6 / +0.4 |
| simpleTailsitterSim, `--set position_attitude_mapping=NDI` (NDI limits) | new | 60.7 | 8.2 / 12.2 | 1.2 / +1.3 |

## Elevon freestream ratio from the companion (`ext_model_use_elevon`), 2026-12-14

INDI's tailsitter servo effectiveness is `cd (omega^2 + ratio V^2)`. The ratio used to be hardcoded
(0.5 rho A_prop / k = 5491) and is now `indi_tails_freestream`. aero_id fits it as Ce_m, Ce_n; with
the prop-wash terms of layout 3 the FC forms `Ce / w2d` and uses it with aero_id's regressor
`|V| max(-w, 0)` (the fitted ratio is about cos(alpha) smaller than the `V_z^2` one: 4735 / 4330
pitch / yaw against the sim's 5491). The model's wind is subtracted from the speed INDI schedules on.

The DF-switch SIL of AGENTS.md (fit of a first flight at 3 m/s wind, sent 3 s after the plan of the
second flight, then the aero plan), with `--set ext_model_use_elevon=0/1`. `--elevon-freestream-scale 0.6`
gives the sim craft 0.6 of the freestream effectiveness (profile value 1.7x too large; the fit of
that craft gave 2768 / 2714). Metrics while the model is applied, after the climb to 35 m; turns:
horizontal acceleration setpoint > 5 m/s^2; low thrust: lowest quarter of the motor commands.
Mean [min, max] of n runs (the sim noise is not seeded):

| craft | INDI ratio | n | altitude RMS [m] | max above plan [m] | rate error in turns [rad/s] | rate error at low thrust [rad/s] | elevons saturated in turns [%] |
|---|---|---|---|---|---|---|---|
| scale 1.0 | profile 5491 | 4 | 4.4 [1.7, 7.2] | 9.8 [4.5, 14.9] | 4.04 [3.9, 4.3] | 3.11 [2.9, 3.3] | 29.2 [28.1, 30.2] |
| scale 1.0 | learned | 3 | 2.4 [1.5, 3.8] | 6.3 [3.9, 9.2] | 3.98 [3.9, 4.0] | 3.39 [3.1, 3.6] | 26.6 [25.8, 27.7] |
| scale 0.6 | profile 5491 | 3 | 3.8 [2.3, 5.1] | 8.9 [6.5, 10.2] | 4.28 [4.2, 4.4] | 3.75 [3.6, 3.9] | 40.8 [37.2, 43.4] |
| scale 0.6 | learned | 3 | 6.0 [2.0, 13.2] | 11.7 [5.4, 21.7] | 4.02 [3.4, 4.5] | 2.96 [2.3, 3.6] | 45.8 [42.1, 52.5] |

No clear improvement: the ranges overlap (the same settings give 1.7 to 7.2 m altitude RMS), only
the elevon saturation in turns differs consistently, and in opposite directions for the two crafts. The
elevons saturate in a quarter to half of the turn time either way, so the turns are limited by
authority rather than by the effectiveness model. With the `V_z^2` regressor the learned ratio (too
small by cos(alpha)) was clearly worse in a first run (altitude RMS 9.8 m, 17 m above the plan).

```sh
python support/companion/aero_id/sim_aero_id.py --winds "0,3,0" --sim-args="--hover-time 20 --elevon-freestream-scale 0.6" --out obj/sim_fs06
cd obj/sim_fs06/flight2 && python ../../../support/simulation/windSpinTailsitterSim.py \
    --sil ../../main/indiflight_MOCKUP.so --sil-profile-txt ../../../configs/profiles/DarkO_TTH_Opti.txt \
    --hover-time 20 --no-vis --no-real-time --waypoints --wind 0 3 0 --waypoint-time 180 \
    --ext-model ../w0_3_0/fits.jsonl --ext-model-after-waypoints 3 --elevon-freestream-scale 0.6 \
    --set ext_model_mode=2 --set ext_model_use_elevon=1
```

## With throw and learning: `indi_use_accel_for_thrust` of the learned INDI profile, 2026-12-14

With `learner_apply_indi_profile` / `learner_apply_position_profile` the flight after the learner
query uses INDI profile 2 and position profile 2. In DarkO_TTH_Opti INDI profile 2 has
`indi_use_accel_for_thrust = 1` (profile 0: 0, the tag had 1 in profile 2 as well), and position
profile 2 is NDI at 800 cm/s^2 (the tag's had no mapping line, so DF, at 1000). `--aero-plan --learn`
now also sets the plan in position profile 2, and `--set ip2.NAME=VALUE` sets INDI profile 2:

```sh
python support/simulation/windSpinTailsitterSim.py --sil obj/main/indiflight_MOCKUP.so \
    --sil-profile-txt configs/profiles/DarkO_TTH_Opti.txt --no-vis --no-real-time --wind 0 3 0 \
    --throw --learn --aero-plan --set pp2.position_attitude_mapping=DF --set ip2.indi_use_accel_for_thrust=0
```

Fast legs, from reaching 35 m to the last leg:

| learned profiles | n | result | mean / max speed [m/s] | altitude error RMS [m] | max above plan [m] |
|---|---|---|---|---|---|
| no learning (profile 0, DF), reference | 1 | ok | 16.1 / 21.5 | 0.9 | +2.2 |
| pp2 NDI (as committed), accel_for_thrust 1 | 1 | to 181 m | | | |
| pp2 NDI, accel_for_thrust 0 | 1 | to 164 m | | | |
| pp2 DF, accel_for_thrust 1 | 3 | to 53-77 m; one sank to the ground after the throw | 13.3-19.0 / 25 | 8.2-19.7 | +18 to +42 |
| pp2 DF, accel_for_thrust 0 | 3 | ok | 17.1-17.8 / 22 | 0.8-1.0 | +2.2 to +2.7 |

DF with `accel_for_thrust = 0` gives the flight without learning back; with 1 it balloons in every
run. NDI in position profile 2 balloons either way.
