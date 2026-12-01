# aero_id wind modes on the SIL: ablation

2026-12-01, branch `aero-id-direction`, after `9d1ac7e98`, profile `DarkO_ThrowToHover` (with
`learner_mode_fx = 6`). Nine fresh SIL flights, each fitted with the four wind modes of aero_id,
plus `direction` with the local search. The results are checked against the simulated craft.
This file has the commands to reproduce everything, including the other aero_id checks.

## Summary

- **`direction` (the default) is as accurate as `global` whenever there is a spin.**
  - The onboard direction is within 0.2° of the true wind.
  - Cxu is within 0.4 % of `global`'s, and identical in wind.
  - The fit after the flight takes 0.16–0.24 s instead of 1.7–3.8 s.
- **Without a spin it falls back to the global search.** There is then no valid onboard estimate, so it gives the same result and run time as `global`.
- **The local search (`--max-dir-change 20`) changed nothing on these flights.** It moved the direction by at most 0.2°, below the 0.5° at which the coarse grid would be rebuilt. It cost 0.7–1.1 s. It is for a real onboard estimate that is a few degrees off, which the SIL does not produce.
- **`spin` estimates the wind speed from the spin alone**, which makes it 0.05 m/s high in one flight. Cxu is then 3.5 % low (B, NE). Elsewhere it is as good as `global`. The same mode was 5–6 % low on the earlier flights of scenario A, so this varies from flight to flight.
- **`fixed`** gets the true wind and leaves Cxu 1.1 to 1.7 % low. That is the bias of the rest of the pipeline. The estimated wind speed absorbs part of it, so the other modes can come out closer.
- **Common to all modes:**
  - d0 is within 0.006 rad.
  - The lift direction is within 0.11° of 0.
  - Cmq is −0.3 to −5 % off.
  - Cnr is −4.7 to −8 % off.

## Results

There are three winds per scenario, written as 0 / W / NE:
- no wind;
- 3 m/s from the W (`0,3,0`, NED where the air moves to);
- 2.83 m/s from the NE (`-2,-2,0`).

Truth: phi 0.330, Cxu 0.3106, d0 (−0.362, −0.154), lift direction 0°. "wind from" is where the
fit got its direction:
- `lock`: the onboard estimate;
- `+ local`: plus the local search;
- `search`: the global search;
- `given`: the true wind;
- `none`: too little wind to tell a direction.

The final fit was timed on an i7-12700H, one thread. The Pi Zero 2 W is estimated to be 10 to 25
times slower (`aeroModelComparisonPhi0.md`).

| scenario | mode | wind from | Cxu err | dir. err (W / NE) | speed err m/s (W / NE) | phi | final fit s |
|---|---|---|---|---|---|---|---|
| A throw, prober, spin | `direction` | lock / lock / lock | −1.5 / −1.2 / −1.0 % | 0.1 / 0.0° | +0.00 / −0.00 | 0.333 / 0.319 / 0.313 | 0.16–0.24 |
| A throw, prober, spin | `direction`, local | lock + local | −1.5 / −1.2 / −1.0 % | 0.1 / 0.0° | +0.00 / −0.00 | 0.333 / 0.319 / 0.313 | 0.93–1.25 |
| A throw, prober, spin | `global` | none / search / search | −1.5 / −1.2 / −1.0 % | 0.0 / 0.2° | +0.00 / −0.00 | 0.331 / 0.319 / 0.313 | 1.73–3.82 |
| A throw, prober, spin | `spin` | none / search / search | −1.5 / −1.3 / −1.3 % | 0.2 / 0.1° | +0.00 / +0.00 | 0.331 / 0.328 / 0.329 | 1.03–1.16 |
| A throw, prober, spin | `fixed` | given | −1.5 / −1.2 / −1.1 % | – | – | 0.331 / 0.327 / 0.328 | 0.17–0.27 |
| B takeoff, spin | `direction` | lock / lock / lock | −2.1 / −1.1 / −0.8 % | 0.2 / 0.0° | −0.01 / −0.01 | 0.335 / 0.345 / 0.345 | 0.17–0.21 |
| B takeoff, spin | `direction`, local | lock + local | −2.1 / −1.1 / −0.8 % | 0.2 / 0.0° | −0.01 / −0.01 | 0.335 / 0.345 / 0.345 | 0.88–1.32 |
| B takeoff, spin | `global` | none / search / search | −1.7 / −1.1 / −0.8 % | 0.0 / 0.1° | −0.01 / −0.01 | 0.318 / 0.344 / 0.345 | 2.11–3.61 |
| B takeoff, spin | `spin` | none / search / search | −1.7 / −2.0 / −3.5 % | 0.2 / 0.1° | +0.01 / +0.05 | 0.318 / 0.356 / 0.364 | 0.93–1.14 |
| B takeoff, spin | `fixed` | given | −1.7 / −1.5 / −1.3 % | – | – | 0.318 / 0.353 / 0.347 | 0.18–0.20 |
| C takeoff, no spin | `direction` (both) | none / search / search | −1.7 / −2.1 / −0.5 % | 0.5 / 0.0° | +0.02 / −0.02 | 0.321 / 0.319 / 0.338 | 1.42–2.93 |
| C takeoff, no spin | `global`, `spin` | none / search / search | −1.7 / −2.1 / −0.5 % | 0.5 / 0.0° | +0.02 / −0.02 | 0.321 / 0.319 / 0.338 | 1.38–2.86 |
| C takeoff, no spin | `fixed` | given | −1.7 / −1.6 / −1.1 % | – | – | 0.321 / 0.324 / 0.343 | 0.14–0.18 |

- **Onboard lock** (`direction`): with a spin, every flight locked when the spin sampling stopped. The
  locked directions were 269.9 to 270.2° (W) and 45.0° (NE). In zero wind the onboard direction is
  noise (116 to 117°), and the grid finds 0 m/s along it.
- **Zero wind, B:** `direction` gives phi 0.335 and Cxu −2.1 %, against 0.318 and −1.7 % for the others.
  That is the only case where the meaningless direction made a visible difference.
- **Not covered:**
  - The ground check: the SIL log starts after arming, already climbing. The selftest covers it.
  - Gusts, unmodelled aerodynamics and a worse velocity estimate. The simulated craft has exactly
    this model's structure and a constant wind.
  - Winds above 3 m/s: at 4 to 5 m/s the onboard estimator was up to 6.6° off or never valid, and the
    flights with learning climbed away (`support/simulation/windWaypointFindings.md`).

The full table, with Czu, Cmq, Cnr, the lift direction, Phi_rot[0,0], the d0 error and the solve
time per flight, is in the appendix.

## How to reproduce

All commands run from the repo root, with the Python environment of the simulation. In total the
flights take about 4 minutes (3 parallel flights per scenario) and the fits about 5 minutes.

```sh
# 1. SIL library and the stream decoder
make TARGET=MOCKUP PROFILE=DarkO_ThrowToHover YES=y -j16
make -C support/companion/bbstream

# 2. Fly the nine flights (logs in $O/<scenario>/w*/logs-mockup; the default aero_id runs once on each, tag "fly")
O=obj/aero_id_ablation_c; W="0,0,0;0,3,0;-2,-2,0"
python support/companion/aero_id/sim_aero_id.py --winds "$W" --jobs 3 --refly --sim-args="--throw --learn" \
    --tag fly --out $O/A_throw_learn_spin
python support/companion/aero_id/sim_aero_id.py --winds "$W" --jobs 3 --refly --sim-args="--hover-time 20" \
    --tag fly --out $O/B_takeoff_spin
python support/companion/aero_id/sim_aero_id.py --winds "$W" --jobs 3 --refly --sim-args="--hover-time 20 --spin-dirs none" \
    --tag fly --out $O/C_takeoff_nospin

# 3. Fit every mode on the same logs (no --refly), one job at a time and one BLAS thread for comparable times
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
fit() { python support/companion/aero_id/sim_aero_id.py --winds "$W" --jobs 1 --out "$O/$sc" "$@"; }   # bash and zsh
for sc in A_throw_learn_spin B_takeoff_spin C_takeoff_nospin; do
  fit --tag direction                                           > $O/$sc/report_direction.txt
  fit --tag direction_local --aero-id-args="--max-dir-change 20" > $O/$sc/report_direction_local.txt
  fit --tag global          --aero-id-args="--wind-mode global"  > $O/$sc/report_global.txt
  fit --tag spin            --aero-id-args="--wind-mode spin"    > $O/$sc/report_spin.txt
  fit --tag fixed           --true-wind                          > $O/$sc/report_fixed.txt
done

# 4. The table against the truth
python support/LogAnalysis/aeroIdAblation.py $O --modes direction direction_local global spin fixed \
    --json $O/ablation.json > $O/ablation.md
```

**Files per flight**, in `$O/<scenario>/w<N>_<E>_<D>/`:
- `console.txt`: the simulator command and its output;
- `fits_<tag>.jsonl`: the fits;
- `aero_id_<tag>.txt`: aero_id's log, with the lock, the searches and the timings.

`report_<tag>.txt` compares each run with the truth and ends in `N of 3 winds passed` (Cxu and Czu
within 5 %, wind speed within 5 % + 0.1 m/s). All 15 reports passed.

The flights are deterministic in the simulation, but their numbers changed with the firmware and
the profile: they are not the flights of the README of `aero-id-global-only`.

## The other checks

| check | command | what it shows | last run |
|---|---|---|---|
| selftest (numpy only, also on the Pi) | `python3 support/companion/aero_id/selftest.py` | Synthetic samples made with the model: `global` recovers wind, phi, d0 and Phi. Also checked: `spin`, `fixed`, and `direction`, where the live coarse grid equals a rebuild from the buffer, the onboard lock happens after the spin, the local search works and the fallback to the global search works. Plus the ground check and the live path through the CLI. | all passed |
| against the reference code | `python support/companion/aero_id/test_aero_id.py <LOG> --wind 0 3 0` with `<LOG>` = `$O/A_throw_learn_spin/w0_3_0/logs-mockup/LOG00001.BFL` | Filters against the firmware PT1 and `sosfilt`; weights, actuation, aero and R² against dense least squares with `tailsitter_id/aero_fit.py`'s regressors; the grid result is the minimum of the exact cost | all passed |
| SIL end to end | `python support/companion/aero_id/sim_aero_id.py --winds "0,3,0;-2,-2,0"` | One flight per wind through `bbstream_cli` and the default mode, Cxu and Czu within 5 % | 9 of 9 (step 2 above) |
| model comparison | `support/LogAnalysis/aeroModelComparison.md`, `aeroModelComparisonPhi0.md` | aero_id against tailsitterGlobalPhi and tailsitterFFAero, the lift direction, phi = 0, run times | see there |

## Appendix: full table

From `aeroIdAblation.py`. The d0 error is the larger of the two angles' errors, in rad. The solve
time is the final fit per flight.

| scenario | wind (N,E) | mode | wind from | dir. err | speed (true) | phi | d0 err | Cxu | Czu | Cmq | Cnr | psi lift | Phi_rot[0,0] | solve s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A_throw_learn_spin | 0,0 | direction | lock | –° | 0.00 (0.00) | 0.333 | 0.005 | -1.5 % | -1.9 % | -5.0 % | -7.2 % | +0.06° | -1.54 % | 0.16 |
| A_throw_learn_spin | 0,0 | direction_local | lock + local | –° | 0.00 (0.00) | 0.333 | 0.005 | -1.5 % | -1.9 % | -5.0 % | -7.2 % | +0.06° | -1.54 % | 1.25 |
| A_throw_learn_spin | 0,0 | global | none | –° | 0.00 (0.00) | 0.331 | 0.005 | -1.5 % | -2.2 % | -4.6 % | -7.7 % | +0.03° | -1.51 % | 1.73 |
| A_throw_learn_spin | 0,0 | spin | none | –° | 0.00 (0.00) | 0.331 | 0.005 | -1.5 % | -2.2 % | -4.6 % | -7.7 % | +0.03° | -1.51 % | 1.06 |
| A_throw_learn_spin | 0,0 | fixed | given | –° | 0.00 (0.00) | 0.331 | 0.005 | -1.5 % | -2.2 % | -4.6 % | -7.7 % | +0.03° | -1.51 % | 0.17 |
| A_throw_learn_spin | 0,3 | direction | lock | 0.1° | 3.00 (3.00) | 0.319 | 0.001 | -1.2 % | -2.0 % | -4.0 % | -5.1 % | -0.02° | -1.18 % | 0.24 |
| A_throw_learn_spin | 0,3 | direction_local | lock + local | 0.1° | 3.00 (3.00) | 0.319 | 0.001 | -1.2 % | -2.0 % | -4.0 % | -5.1 % | -0.02° | -1.18 % | 0.96 |
| A_throw_learn_spin | 0,3 | global | search | 0.0° | 3.00 (3.00) | 0.319 | 0.001 | -1.2 % | -2.0 % | -4.0 % | -5.1 % | -0.04° | -1.16 % | 3.12 |
| A_throw_learn_spin | 0,3 | spin | search | 0.2° | 3.00 (3.00) | 0.328 | 0.001 | -1.3 % | -2.0 % | -4.4 % | -6.2 % | -0.03° | -1.32 % | 1.03 |
| A_throw_learn_spin | 0,3 | fixed | given | 0.0° | 3.00 (3.00) | 0.327 | 0.001 | -1.2 % | -1.8 % | -4.3 % | -6.1 % | -0.04° | -1.15 % | 0.27 |
| A_throw_learn_spin | -2,-2 | direction | lock | 0.0° | 2.83 (2.83) | 0.313 | 0.006 | -1.0 % | -1.7 % | -4.4 % | -5.2 % | -0.02° | -0.97 % | 0.24 |
| A_throw_learn_spin | -2,-2 | direction_local | lock + local | 0.0° | 2.83 (2.83) | 0.313 | 0.006 | -1.0 % | -1.7 % | -4.4 % | -5.2 % | -0.02° | -0.97 % | 0.93 |
| A_throw_learn_spin | -2,-2 | global | search | 0.2° | 2.83 (2.83) | 0.313 | 0.006 | -1.0 % | -1.7 % | -4.4 % | -5.3 % | -0.04° | -0.98 % | 3.82 |
| A_throw_learn_spin | -2,-2 | spin | search | 0.1° | 2.83 (2.83) | 0.329 | 0.006 | -1.3 % | -1.9 % | -4.9 % | -6.4 % | -0.03° | -1.32 % | 1.16 |
| A_throw_learn_spin | -2,-2 | fixed | given | 0.0° | 2.83 (2.83) | 0.328 | 0.006 | -1.1 % | -1.7 % | -4.8 % | -6.3 % | -0.04° | -1.15 % | 0.27 |
| B_takeoff_spin | 0,0 | direction | lock | –° | 0.00 (0.00) | 0.335 | 0.000 | -2.1 % | -2.6 % | -2.2 % | -6.8 % | +0.11° | -2.10 % | 0.17 |
| B_takeoff_spin | 0,0 | direction_local | lock + local | –° | 0.00 (0.00) | 0.335 | 0.000 | -2.1 % | -2.6 % | -2.2 % | -6.8 % | +0.11° | -2.10 % | 1.32 |
| B_takeoff_spin | 0,0 | global | none | –° | 0.00 (0.00) | 0.318 | 0.000 | -1.7 % | -2.4 % | -1.2 % | -7.8 % | +0.02° | -1.75 % | 2.11 |
| B_takeoff_spin | 0,0 | spin | none | –° | 0.00 (0.00) | 0.318 | 0.000 | -1.7 % | -2.4 % | -1.2 % | -7.8 % | +0.02° | -1.75 % | 1.10 |
| B_takeoff_spin | 0,0 | fixed | given | –° | 0.00 (0.00) | 0.318 | 0.000 | -1.7 % | -2.4 % | -1.2 % | -7.8 % | +0.02° | -1.75 % | 0.18 |
| B_takeoff_spin | 0,3 | direction | lock | 0.2° | 2.99 (3.00) | 0.345 | 0.001 | -1.1 % | -1.8 % | -2.6 % | -5.0 % | -0.03° | -1.10 % | 0.21 |
| B_takeoff_spin | 0,3 | direction_local | lock + local | 0.2° | 2.99 (3.00) | 0.345 | 0.001 | -1.1 % | -1.8 % | -2.6 % | -5.0 % | -0.03° | -1.10 % | 0.88 |
| B_takeoff_spin | 0,3 | global | search | 0.0° | 2.99 (3.00) | 0.344 | 0.001 | -1.1 % | -1.8 % | -2.6 % | -4.9 % | -0.01° | -1.10 % | 2.76 |
| B_takeoff_spin | 0,3 | spin | search | 0.2° | 3.01 (3.00) | 0.356 | 0.001 | -2.0 % | -2.5 % | -3.3 % | -6.7 % | -0.06° | -1.96 % | 0.93 |
| B_takeoff_spin | 0,3 | fixed | given | 0.0° | 3.00 (3.00) | 0.353 | 0.001 | -1.5 % | -2.0 % | -3.0 % | -6.1 % | -0.04° | -1.50 % | 0.20 |
| B_takeoff_spin | -2,-2 | direction | lock | 0.0° | 2.81 (2.83) | 0.345 | 0.002 | -0.8 % | -1.3 % | -2.7 % | -4.7 % | -0.00° | -0.79 % | 0.21 |
| B_takeoff_spin | -2,-2 | direction_local | lock + local | 0.0° | 2.81 (2.83) | 0.345 | 0.002 | -0.8 % | -1.3 % | -2.7 % | -4.7 % | -0.00° | -0.79 % | 0.89 |
| B_takeoff_spin | -2,-2 | global | search | 0.1° | 2.81 (2.83) | 0.345 | 0.002 | -0.8 % | -1.3 % | -2.7 % | -4.7 % | -0.01° | -0.79 % | 3.61 |
| B_takeoff_spin | -2,-2 | spin | search | 0.1° | 2.88 (2.83) | 0.364 | 0.003 | -3.5 % | -4.2 % | -4.6 % | -8.0 % | -0.04° | -3.47 % | 1.14 |
| B_takeoff_spin | -2,-2 | fixed | given | 0.0° | 2.83 (2.83) | 0.347 | 0.002 | -1.3 % | -1.6 % | -3.1 % | -6.0 % | -0.03° | -1.31 % | 0.20 |
| C_takeoff_nospin | 0,0 | direction | none | –° | 0.00 (0.00) | 0.321 | 0.001 | -1.7 % | -2.2 % | -0.3 % | -8.0 % | +0.02° | -1.70 % | 1.42 |
| C_takeoff_nospin | 0,0 | direction_local | none | –° | 0.00 (0.00) | 0.321 | 0.001 | -1.7 % | -2.2 % | -0.3 % | -8.0 % | +0.02° | -1.70 % | 1.42 |
| C_takeoff_nospin | 0,0 | global | none | –° | 0.00 (0.00) | 0.321 | 0.001 | -1.7 % | -2.2 % | -0.3 % | -8.0 % | +0.02° | -1.70 % | 1.40 |
| C_takeoff_nospin | 0,0 | spin | none | –° | 0.00 (0.00) | 0.321 | 0.001 | -1.7 % | -2.2 % | -0.3 % | -8.0 % | +0.02° | -1.70 % | 1.38 |
| C_takeoff_nospin | 0,0 | fixed | given | –° | 0.00 (0.00) | 0.321 | 0.001 | -1.7 % | -2.2 % | -0.3 % | -8.0 % | +0.02° | -1.70 % | 0.14 |
| C_takeoff_nospin | 0,3 | direction | search | 0.5° | 3.02 (3.00) | 0.319 | 0.002 | -2.1 % | -2.6 % | -2.5 % | -5.6 % | +0.01° | -2.06 % | 2.62 |
| C_takeoff_nospin | 0,3 | direction_local | search | 0.5° | 3.02 (3.00) | 0.319 | 0.002 | -2.1 % | -2.6 % | -2.5 % | -5.6 % | +0.01° | -2.06 % | 2.51 |
| C_takeoff_nospin | 0,3 | global | search | 0.5° | 3.02 (3.00) | 0.319 | 0.002 | -2.1 % | -2.6 % | -2.5 % | -5.6 % | +0.01° | -2.06 % | 2.43 |
| C_takeoff_nospin | 0,3 | spin | search | 0.5° | 3.02 (3.00) | 0.319 | 0.002 | -2.1 % | -2.6 % | -2.5 % | -5.6 % | +0.01° | -2.06 % | 2.44 |
| C_takeoff_nospin | 0,3 | fixed | given | 0.0° | 3.00 (3.00) | 0.324 | 0.001 | -1.6 % | -2.2 % | -2.4 % | -6.0 % | +0.03° | -1.64 % | 0.18 |
| C_takeoff_nospin | -2,-2 | direction | search | 0.0° | 2.81 (2.83) | 0.338 | 0.001 | -0.5 % | -1.0 % | -2.8 % | -4.7 % | -0.01° | -0.47 % | 2.88 |
| C_takeoff_nospin | -2,-2 | direction_local | search | 0.0° | 2.81 (2.83) | 0.338 | 0.001 | -0.5 % | -1.0 % | -2.8 % | -4.7 % | -0.01° | -0.47 % | 2.93 |
| C_takeoff_nospin | -2,-2 | global | search | 0.0° | 2.81 (2.83) | 0.338 | 0.001 | -0.5 % | -1.0 % | -2.8 % | -4.7 % | -0.01° | -0.47 % | 2.75 |
| C_takeoff_nospin | -2,-2 | spin | search | 0.0° | 2.81 (2.83) | 0.338 | 0.001 | -0.5 % | -1.0 % | -2.8 % | -4.7 % | -0.01° | -0.47 % | 2.86 |
| C_takeoff_nospin | -2,-2 | fixed | given | 0.0° | 2.83 (2.83) | 0.343 | 0.001 | -1.1 % | -1.6 % | -3.1 % | -6.0 % | -0.03° | -1.09 % | 0.16 |
