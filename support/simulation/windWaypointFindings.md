# Wind, waypoints and learning on the DarkO tailsitter: findings (2026-11)

Simulation study with `windSpinTailsitterSim.py` and `windWaypointCampaign.py` (DarkO tailsitter, throw,
wind estimation by spinning, then the 16 waypoint plan of `flight/pos_ctl.c`). Commands to reproduce
every table are in [windWaypointCampaign.md](windWaypointCampaign.md). Everything here is simulation
only, one craft, one seed per scenario. "Crash" means ground contact or divergence in the sim.

## What was built

| Change | Where |
|---|---|
| Waypoint plan turned into the estimated wind, so that the fast legs are headwind legs. Setting `position_waypoints_into_wind` (default 0). Needs a valid wind estimate, otherwise the plan is not turned. | `flight/pos_ctl.c` |
| New learner mode: bit 4 of `learner_mode_fx/act/hover` keeps learning for `learner_flight_timeout_ms` (default 1000) after the probing ended. | `flight/learner.c` |
| `learner_position_i_ratio` (default 10 = the old `D/10`): integral gain of the learned position profile as a percentage of its D gain. | `flight/learner.c` |
| `position_max_horizontal_iterm` and `position_max_vertical_iterm` (cm/s) in the CLI. The defaults are unchanged (500 and 50). | `cli/settings.c` |
| The learner no longer overwrites `vert_max_a_up` / `vert_max_a_down` (it set 2500 / 500 for tailsitters). The limits come from the profile. | `flight/learner.c` |
| `DarkO_ThrowToHover.txt`: position profile 2 (learned) has the same limits as profile 0, horizontal I 10, I limits 1000 / 500. Learned gains are still the learner's. | `configs/profiles/` |
| Sim: `--waypoints`, `--set`, `--summary-json`, and the campaign script that runs scenarios in parallel and copies the logs. | `support/simulation/` |

Parameter group versions: position profile 2 to 3 and learner 6 to 8, so users' stored values of those groups
reset to defaults. The configurator decoder (branch `dev/decoder-tailsitter-aero-learning` in
`indiflight-configurator-web`) knows the `wind_*` fields. The installed `indiflight_log_tools` 0.7.0 does
not; use the one in `support/LogAnalysis`.

## Findings

### 1. Turning the plan into the wind works

With the wind estimate valid, 87 to 100 % of the samples on the fast legs have a ground track within 20 degrees
of the wind-from direction (3 m/s, four wind directions tested). The wind direction estimate is within about
1 degree at 3 m/s. It is meaningless without wind (no wind: errors of 20 to 80 degrees, so the plan is turned
by an arbitrary angle), and at 5 m/s it is off by up to 23 degrees in some runs (tilt reaches 41 degrees and
only one spin direction was valid in the worst one).

### 2. The plan stalled about 1 m short of waypoints

The craft hovered 0.8 to 1.5 m downwind of the waypoint at the end of a headwind leg, outside the 0.5 m
tolerance, for the rest of the run. Cause, read from the firmware's integrator during a stall in the SIL:

- Position control integrates the velocity error in the attitude (body) frame and limits the x/y part with
  `horz_max_iterm` and the z part with `vert_max_iterm`.
- For this tailsitter the horizontal error along the heading ends up in the body z part. In the stall that part
  sits at exactly the vertical limit (`vert_max_iterm` = 50 cm/s, so 0.5 m/s*s times `vert_i`) for the whole run,
  while the horizontal part is far from its limit. Integration itself is running (never saturated, 1 ms steps).
- The frame mapping was not traced in the code, only observed. Traced later (2026-12): the frame was the full hover
  attitude (`getHoverAttitudeQuaternion()`), tilted by 20 to 30 degrees into the wind, so part of the horizontal error
  went into the vertical integrator. The integrator is now in NED, plus an optional horizontal one in the heading
  frame (`position_horizontal_body_i`); the trajectory tracker (spin) uses both and no longer resets them.

Raising `position_max_vertical_iterm` to 500 fixed the stalls at 3 m/s (finding 6). The default is unchanged
(50), so other tailsitter profiles probably stall the same way until they set it.

### 3. The learned position profile was slower than the fixed one

- The learned P and D (2.2 and 2.0) are close to profile 0 (2.5 and 2.2). The I gain is `D * ratio`, so it was
  0.2 at the old ratio 10 and 0.5 at 25, against 1.0 in profile 0.
- The learned profile had `position_max_horizontal_speed` 5 m/s against 15 m/s: ground speed on the fast legs
  peaked at 4.5 m/s against 6.3 m/s. Raising it was not enough on its own: plan times stayed 101 to 127 s
  against 84 s with learning off.
- A higher I ratio (50) shortened the plans (95 to 111 s) but increased the height error rms from about 3.4 m to
  4.8 m or more.

### 4. 5 m/s wind with learning: the craft climbed away

- With learning on at 5 m/s the craft ended up at 16 m or more and kept climbing at about 0.3 m/s with the vertical
  acceleration setpoint saturated at exactly 5.00 m/s^2. Learning off wandered but recovered.
- The saturation was the learner overwriting the profile's `vert_max_a_down` with 500. My experiments with
  `pp2.position_max_downwards_accel` had no effect for that reason. Raising it to 1000 in a temporary build stopped
  the climb but made three of four runs hit the ground (10 m/s^2 is too much, intermediate values were not tried).
- Stopping the overwrite and giving the learned profile the limits of profile 0 (down accel 6 m/s^2, down speed
  1.5 m/s) removed the runaway at 5 m/s: height error rms 0.5 to 2.0 m, lowest point 1.8 m (was 12 to 41 m and a
  craft stuck at 16 m or higher). The craft still reaches 11 to 12 m before the waypoints at 5 m/s, against
  9 m with learning off, part of it from the 6 m throw height set in the sim.
- Vertical gains: the learned vertical gains equal profile 0 (P about 20, D about 8). Raising them via
  `learner_zeta_*_vert` changed nothing in the timeout mode, so they were not the problem.
- Bisecting what the learner applies: with neither learned profile applied, the 5 m/s runs recover. The learned
  position profile alone reproduced the runaway, the learned INDI profile alone gave large excursions but
  recovered.

### 5. The learned model

Compared with a no-wind run just after the probing (relative difference of the fitted coefficients):

| coefficients | 3 m/s | 5 m/s, timeout mode | 5 m/s, fx = 3 |
|---|---|---|---|
| force x (`fx_x`) | 2.14 | 1.21 | 1.47 |
| force y (`fx_y`) | 0.65 | 0.67 | 2.14 |
| force z (`fx_z`) | 0.67 | 0.27 | 0.52 |
| roll rate (`fx_p`) | 0.29 | 0.06 | 0.16 |
| pitch rate (`fx_q`) | 0.18 | 0.04 | 0.16 |
| yaw rate (`fx_r`) | 1.22 | 0.85 | 1.48 |

The roll and pitch models hardly change. The force model and the yaw model do. This did not explain the climb:
replacing the learned forces by the profile's values (`learner_hardcode_linear_forces`) changed nothing at 5 m/s.

### 6. Results with the vertical I limit at 500 (`vert_iterm` run)

Position profile 0 and 2 have the same limits; learned I ratio 25; 180 s plan limit.

| mode | 0 3 0 | 3 0 0 | 0 5 0 | 0 0 0 |
|---|---|---|---|---|
| learning off | done, 75 s | done, 75 s | no, 14 of 15 switches | done, 63 s |
| `learner_mode_fx = 3` | done, 104 s | done, 89 s | no, 6 switches, height err rms 93 m | done, 67 s |
| timeout mode (`learner_mode_fx = 6`) | done, 92 s | done, 88 s | no, 11 switches, height err rms 25 m | done, 66 s |

The wind is given in NED, m/s (where the air moves to). No run hit the ground (lowest point 1.98 m). The 0 3 0
runs with `position_waypoints_into_wind = 0` also finish (86 to 110 s). The logs of this run are in
`logs-campaign/vert_iterm/` (gitignored).

The timeout mode and `learner_mode_fx = 3` are not clearly different in these runs. In the logs, the fit of the
timeout mode stops at the end of the probing plus the timeout (verified with 0 and 3000 ms).

## Open issues

- **5 m/s still fails** for all modes. With learning the height excursions are large (rms 25 and 93 m). Not
  investigated. The vertical acceleration limit (6 m/s^2) is a candidate, the learned model is not.
- **Height excursions on the into-wind legs:** height error rms is 1.5 to 2.8 m with the plan turned into the wind
  against 0.4 to 0.9 m with it off. Not investigated.
- **The integrator frame:** the body z limit issue (finding 2) is a property of the position controller for
  tailsitters, not of the learner. Worth fixing properly (limit by direction in NED, or integrate in a
  gravity-aligned frame) instead of per-profile settings.
- Learning is still 14 to 28 s slower than learning off at 3 m/s.
- Other profiles that use the learner on tailsitters lose the hardcoded 2500 / 500 vertical acceleration limits:
  they now get the position profile defaults unless the profile sets them.
- The waypoint tolerance (0.5 m) is tight for the hover accuracy in wind. In several runs that finish the plan, the
  craft is about 2 m from the final waypoint in the last 5 s of the log. Not investigated.
