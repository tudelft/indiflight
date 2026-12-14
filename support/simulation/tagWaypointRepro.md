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
tracking. The rest of profile 0 (vertical P/D 50/50, downward acceleration limit 1000) is kept: it is
as good as the tag's 8/15 and 600 with the old lift, and better with the new one.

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

The aero plan in `windSpinTailsitterSim.py` (0.564 kg, `TailsitterPhi`) does not reproduce the tag
with the new lift, whatever the profile (DF with either model, accelerations 600 to 1200, speed limits
17 to 25 m/s): the craft balloons 30 to 120 m in the turns. Its elevons have only the prop wash
(`TailsitterPhi`, no freestream term as in `TailsitterPhiFF`); with the low drag of the new lift the
thrust, and so the elevon authority, drops at speed, the elevons saturate (u2/u3 at 0.4) and DF asks
for reverse thrust when braking. With the old lift and the tag's position profile it does fly the
plan (41 s, 12.9 / 17.5 m/s, altitude RMS 1.1 m). Use `simpleTailsitterSim.py` for this comparison.
