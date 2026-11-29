# Wind waypoint campaign: how to reproduce the results

`windWaypointCampaign.py` runs `windSpinTailsitterSim.py` (throw, wind estimation by spinning,
then the waypoint plan of `flight/pos_ctl.c`, turned into the wind with
`position_waypoints_into_wind`) for several winds and learner modes, in parallel. Each run has
its own directory below `--out` (default `logs-campaign/<timestamp>`) with `console.txt`,
`summary.json`, the log, and `results.md/.json/.csv` for the table.

Build first: `make TARGET=MOCKUP PROFILE=DarkO_ThrowToHover YES=y`. The analysis needs
`indiflight_log_tools` with the `wind_*` decoding (`support/LogAnalysis/indiflight_log_tools`);
put it on `PYTHONPATH` if the installed one is older. Run from the repo root.
All commands use the profile `configs/profiles/DarkO_ThrowToHover.txt` (learner_position_i_ratio 25).

## Main table: learner modes x winds (about 10 minutes with `--jobs 10`)

```sh
python support/simulation/windWaypointCampaign.py --modes learn_off learn_fx3 learn_timeout \
    --winds 0,3,0 3,0,0 0,5,0 0,0,0 --waypoint-time 180 --jobs 10
```

`learn_off`: no learner. `learn_fx3`: `learner_mode_fx = 3`. `learn_timeout`: `learner_mode_fx = 6`
(learn for `learner_flight_timeout_ms` after the probing, `--timeout-ms`, default 1000). For the
first wind every mode is also flown with the plan not turned into the wind (`_headwind_off`).

## 5 m/s wind with learning: the climb

Only the learning modes climb away at 5 m/s (learning off wanders but recovers).

Variants of vertical gains and limits (`--variant NAME=SET;SET`, settings as `--set`;
`pp2.` addresses position profile 2, the learned one):

```sh
python support/simulation/windWaypointCampaign.py --modes learn_fx3 learn_timeout --winds 0,5,0 \
    --no-off-variant --waypoint-time 180 --variant base= \
    --variant "vgains=learner_zeta_velocity_vert=70;learner_zeta_position_vert=70" \
    --variant "vlimits=pp2.position_max_downwards_accel=1000;pp2.position_max_downwards_speed=300" \
    --variant "both=learner_zeta_velocity_vert=70;learner_zeta_position_vert=70;pp2.position_max_downwards_accel=1000;pp2.position_max_downwards_speed=300"
```

Which learned profile causes it (the learner applies an INDI and a position profile):

```sh
python support/simulation/windWaypointCampaign.py --modes learn_fx3 learn_timeout --winds 0,5,0 \
    --no-off-variant --waypoint-time 180 \
    --variant "no_learned_indi=learner_apply_indi_profile=0" \
    --variant "no_learned_position=learner_apply_position_profile=0" \
    --variant "nothing_applied=learner_apply_indi_profile=0;learner_apply_position_profile=0"
```

Learned force model replaced by the profile's values:

```sh
python support/simulation/windWaypointCampaign.py --modes learn_fx3 learn_timeout --winds 0,5,0 3,0,0 \
    --no-off-variant --waypoint-time 180 \
    --variant "hardcode_forces=learner_hardcode_linear_forces=1;learner_hardcode_g1_fx=306;learner_hardcode_g1_fy=0;learner_hardcode_g1_fz=-1872"
```

## Notes

- The blackbox log of every run is also copied to `<out>/<run name>.BFL`.
- Position profile 2 (learned) has the same limits as profile 0 in `DarkO_ThrowToHover.txt`. The learner only
  writes the gains and yaw_p. Until it was changed, `updateLearnedParameters()` also overwrote `vert_max_a_up`
  (2500) and `vert_max_a_down` (500) for tailsitters: the vertical acceleration setpoint stayed saturated at
  5 m/s^2, and with learning at 5 m/s wind the craft climbed away (the `pp2.` experiments above were run with that).
- `position_max_vertical_iterm` (default 50 cm/s) limits the body z integral of the velocity error. For the tailsitter the
  horizontal error along the heading ends up there, and the default pinned it at 0.5 (times `vert_i`), which left a
  steady offset of about 1 m in wind and made the waypoints stall. `DarkO_ThrowToHover.txt` uses 500.
- Results and what we learned: [windWaypointFindings.md](windWaypointFindings.md).
