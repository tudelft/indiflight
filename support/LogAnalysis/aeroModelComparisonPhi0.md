# Aero model comparison with phi fixed at 0

2026-12-01, branch `aero-id-global-only` at `7d65d32e8`. This report repeats the comparison in
[aeroModelComparison.md](aeroModelComparison.md) with phi held at 0 in every model instead of
fitted. That report is "phi fitted" below. The three SIL flights were not flown again: they are
the same logs, because phi only enters the fits. The truth is unchanged: phi = 0.330,
ψ = 0°, Phi[0,0] = 0.3106.

## Results

The error is relative to the truth Phi_rot[0,0] = 0.3106 (the lift along ψ).

| model | wind (m/s) | ψ lift, phi fitted | ψ lift, phi = 0 | lift error, phi fitted | lift error, phi = 0 |
|---|---|---|---|---|---|
| GlobalPhi | 0 | −2.51° | −2.46° | −0.52 % | +2.07 % |
| FFAero | 0 | 0.00° | +0.01° | −1.51 % | +3.00 % |
| aero_id | 0 | 0.00° | +0.04° | −1.35 % | +2.85 % |
| aero_id | 3.0 from W | −0.02° | −0.14° | −0.79 % | **+7.26 %** |
| aero_id | 2.83 from NE | −0.05° | −0.11° | −0.83 % | +3.10 % |

- **Lift direction.** Fixing phi at 0 changes ψ by at most 0.12°. GlobalPhi's −2.5° offset (Cyu = −0.012) stays, so phi does not cause it.
- **Lift magnitude.** It is about 2 to 3 % too high with phi = 0, against about 1 % too low with phi fitted. With wind from the W, aero_id is 7.3 % high. That run fails `sim_aero_id`'s 5 % check on Cxu and Czu, which makes it 2 of 3 passing; with phi fitted all 3 pass.
- **Wind (aero_id).** The speed is underestimated: 2.89 instead of 3.00 m/s, and 2.80 instead of 2.83. With phi fitted the error was 0.002 m/s. The direction is still within 0.6°.
- **Rate damping gets much worse.** The fit puts the missing phi·Ω² part of the airspeed into the rate terms. For aero_id in zero wind, Cnp goes from +3.7 % to +63 %, Cnr from −8 % to +16 % and Cmq from −7 % to +19 %. With wind, the translational airspeed dominates, so these errors are smaller (Cnp +18 to +32 %). For GlobalPhi, Cnp goes from +93 % to +136 % and Cmq from +38 % to +58 %.
- **Model quality.** aero_id's force R² drops from 0.996–1.000 to 0.990–0.999. Its Mz R² drops from 0.97–0.98 to 0.95–0.97.

Full tables: `obj/aero_model_comparison/comparison_phi0.txt` (phi = 0) and
`comparison_fitted_1t.txt` (phi fitted, single-threaded rerun). The fitted rerun matches
aeroModelComparison.md within 0.2 % on all lift terms. GlobalPhi's phi came out at 0.170
instead of 0.171, and FFAero's at 0.297 instead of 0.293.

## Run time

These were measured on an i7-12700H, one thread (`OPENBLAS_NUM_THREADS=1`, the same for OMP and MKL), one
job at a time. For aero_id the time is the final fit after WAYPOINT_MODE ends. During the flight
it only buffers samples, which keeps up with real time on both machines.

| | wind | phi fitted | phi = 0 | of which wind direction search |
|---|---|---|---|---|
| aero_id final fit | 0 | 2.32 s | 2.15 s | 2.1 / 2.0 s |
| aero_id final fit | 3.0 from W | 3.28 s | 2.40 s | 2.1 / 2.1 s |
| aero_id final fit | 2.83 from NE | 4.54 s | 3.37 s | 3.4 / 3.0 s |
| GlobalPhi (prep + 100 LBFGS epochs) | 0 | 5.3 s | 3.2 s | – |
| FFAero aero fit | 0 | 2.5 s | 0.1 s | – |

- **aero_id saves only 0.2 to 1.2 s (7 to 27 %).** The wind direction search (19 to 28 cost
  evaluations) is 60 to 90 % of the final fit. It already holds phi fixed, at the middle of the
  grid. Fixing phi at 0 only shrinks the speed × phi grid that follows it. That grid goes from 17 × 5 to
  17 × 1 points plus the refinement, and from 0.2–1.2 s to 0.1–0.4 s.
- **Memory.** aero_id's max RSS is 41–84 MB with phi fitted and 41–47 MB with phi = 0. GlobalPhi
  and FFAero (torch, pandas, the whole log) need about 1.6 GB, so they cannot run on the Pi
  Zero 2 W (512 MB) regardless of phi.

### Estimate for the Raspberry Pi Zero 2 W

The Pi Zero 2 W has 4 × Cortex-A53 at 1 GHz and 512 MB LPDDR2. aero_id uses one core. I
estimate it is 10 to 25 times slower per thread than an i7-12700H P-core at up to 4.7 GHz. That
is 4.7 times the clock, an in-order core with about half the IPC, 128-bit NEON instead of AVX2
for the numpy matrix products, and much less memory bandwidth for the Gram matrices built from
the buffer. This range has not been measured. The aero_id README guessed 5 to 10 times, which
is probably optimistic. Running `selftest.py` on the Pi gives the real factor.

| final fit on the Pi | phi fitted | phi = 0 |
|---|---|---|
| no wind | 25 to 60 s | 20 to 55 s |
| 3 m/s | 35 to 80 s | 25 to 60 s |
| 2.8 m/s, 28 direction evaluations | 45 to 115 s | 35 to 85 s |

- **Fixing phi at 0 saves about 5 to 30 s on the Pi.** That is not worth the accuracy cost: 2 to 7 % error on lift and up to 60 % on the rate damping, where fitting phi keeps them within 1.5 % and 9 %.
- **To cut the Pi time, make the direction search cheaper.** It takes 60 to 90 % of the time. The knobs are its coarse speed grid and the 30° heading step.

## aero_id with the firmware's wind direction (`--wind-dir`)

Here aero_id takes the wind direction from the firmware's spin estimator instead of the global
search. The firmware cannot observe the wind speed, so aero_id still finds it on the same
speed × phi grid. This is how the removed `onboard` mode worked. The value used is the last valid
`wind_dir` (`wind_state & 6`) at the start of WAYPOINT_MODE, as `onboard` locked it.

| flight | firmware `wind_dir` (from) | true |
|---|---|---|
| no wind | 119.3° (std 11.6°, meaningless) | – |
| 3.0 m/s | 270.3° (std 0.2°) | 270° |
| 2.83 m/s | 44.9° (std 0.2°) | 45° |

| wind | ψ lift, phi fitted | ψ lift, phi = 0 | lift error, phi fitted | lift error, phi = 0 | wind speed, phi fitted | wind speed, phi = 0 |
|---|---|---|---|---|---|---|
| 0 | +0.04° | +0.02° | −1.40 % | +2.85 % | 0.00 | 0.00 |
| 3.0 from W | −0.03° | −0.10° | −0.78 % | **+7.24 %** | 2.998 | 2.891 |
| 2.83 from NE | −0.03° | −0.07° | −0.83 % | +3.09 % | 2.825 | 2.799 |

- **Accuracy is the same as with the global search.** All terms are within 0.1 % of the global
  results, phi fitted or 0, and the rate terms too. With phi = 0, the run with wind from the W
  fails the 5 % check again.
- **Zero wind:** the meaningless direction does no harm, because the grid finds 0 m/s along it. phi comes out at 0.333 (global: 0.329).
- **Run time of the final fit** (same conditions as above: i7-12700H, one thread). The Pi Zero 2 W
  estimate uses the same unmeasured factor of 10 to 25.

| | wind | phi fitted | phi = 0 | Pi, phi fitted | Pi, phi = 0 |
|---|---|---|---|---|---|
| `--wind-dir` (firmware) | 0 | 0.94 s | 0.27 s | 9 to 25 s | 3 to 7 s |
| `--wind-dir` (firmware) | 3.0 from W | 1.13 s | 0.34 s | 11 to 30 s | 3 to 9 s |
| `--wind-dir` (firmware) | 2.83 from NE | 1.08 s | 0.32 s | 11 to 30 s | 3 to 8 s |
| global (for comparison) | 0 / 3.0 / 2.83 | 2.3 / 3.3 / 4.5 s | 2.1 / 2.4 / 3.4 s | 25 to 115 s | 20 to 85 s |

  Without the direction search, the speed × phi grid is the whole fit. Fixing phi then saves
  about 70 % of it. Using the firmware direction saves 55 to 75 % with phi fitted, and about 90 % with phi = 0. Max RSS is
  85 MB with phi fitted and 46 MB with phi = 0.
- **Recommendation.** If the firmware direction can be trusted, `--wind-dir` with phi fitted fits
  on the Pi in an estimated 10 to 30 s with no loss of accuracy. It depends on the spin: without a
  valid `wind_state` there is no direction, and in zero wind it is noise, which does no harm here.

### Live Gram matrices in `direction` mode

`--wind-mode direction` reads the firmware estimate from the stream. It locks the direction once
the estimate is valid and the spin sampling has stopped: here at the end of the spin, with 9,848
samples buffered. From then on it builds the coarse grid's Gram matrices live. The buffered
samples are caught up 4 blocks per incoming block, which takes about 10 s of flight.
`--wind-dir` locks from the first sample. At the fit, only the two 3 × 3 refinement levels and the
exact fit are computed from the buffer.

The fits are identical to the buffer-only `--wind-dir` runs above. Phi, phi and the wind speed
differ by at most 2e-12 relative, which is the summation order.

| final fit (PC, one thread) | wind 0 / 3.0 / 2.83 | Pi (factor 10 to 25) |
|---|---|---|
| firmware direction, buffer only (above) | 0.94 / 1.13 / 1.08 s | 9 to 30 s |
| firmware direction, live, phi fitted | 0.21 / 0.22 / 0.22 s | 2 to 6 s |
| firmware direction, live, phi = 0 | 0.12 / 0.16 / 0.17 s | 1 to 4 s |
| `--wind-dir`, live, phi fitted | 0.16 / 0.22 / 0.23 s | 2 to 6 s |
| `--wind-dir`, live, phi = 0 | 0.17 / 0.17 / 0.18 s | 2 to 5 s |

- **Cost during the flight.** Stream processing over the whole flight goes from about 1.3 s to
  1.8–2.2 s (PC), which is 1.5 % of one core. On the Pi that is an estimated 15 to 40 % of one core,
  and up to about 5 times as much during the 10 s catch-up.
- **Local search** (`--max-dir-change 20`, branch `aero-id-direction`): 7 evaluations, +0.7 s on the PC
  (0.82–0.97 s in all). It moved the direction by only 0.2°, which is within the 0.5° tolerance, so the
  live coarse grid was kept. A move of more than 0.5° would also rebuild the coarse grid (+0.7 s).
- **phi = 0 now saves only about 0.05 s**, because the refinement levels with a 3 × 1 grid cost almost
  as much as with 3 × 3. Fixing phi is no longer worth its accuracy cost.

## Commands

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
R=obj/aero_model_comparison
# aero_id on the existing logs: reference timing (phi fitted), then phi = 0
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --jobs 1 \
    --aero-id-args="--wind-mode global" --tag global_1t --out $R > $R/sim_global_1t.txt
python support/companion/aero_id/sim_aero_id.py --winds "0,0,0;0,3,0;-2,-2,0" --jobs 1 \
    --aero-id-args="--wind-mode global --phi-grid 0" --tag phi0 --out $R > $R/sim_phi0.txt
# GlobalPhi + FFAero with phi held at 0 (new --fixed-phi), plus the aero_id fits
cd support/LogAnalysis; R=../../obj/aero_model_comparison
python aeroModelComparison.py --nowind-dir $R/w0_0_0 --aero-id-dirs $R/w0_0_0 $R/w0_3_0 $R/wm2_m2_0 \
    --fixed-phi 0 --fits fits_phi0.jsonl --json $R/comparison_phi0.json > $R/comparison_phi0.txt
python aeroModelComparison.py --nowind-dir $R/w0_0_0 --aero-id-dirs $R/w0_0_0 $R/w0_3_0 $R/wm2_m2_0 \
    --fits fits_global_1t.jsonl --json $R/comparison_fitted_1t.json > $R/comparison_fitted_1t.txt
```

The firmware wind direction runs, one per flight with its own `--wind-dir`. Use `--winds=` so
that argparse does not read `-2,...` as an option:

```sh
for wd in "0,0,0:119.3" "0,3,0:270.3" "-2,-2,0:44.9"; do w=${wd%%:*}; a=${wd##*:}
  python support/companion/aero_id/sim_aero_id.py --winds="$w" --jobs 1 --aero-id-args="--wind-dir $a" \
      --tag fwdir --out $R >> $R/sim_fwdir.txt
  python support/companion/aero_id/sim_aero_id.py --winds="$w" --jobs 1 --aero-id-args="--wind-dir $a --phi-grid 0" \
      --tag fwdir_phi0 --out $R >> $R/sim_fwdir_phi0.txt
done
# tables: aeroModelComparison.py as above with --fits fits_fwdir.jsonl / fits_fwdir_phi0.jsonl
```

The live runs used tags `dirfw`, `dirfw_phi0` (`--wind-mode direction`) and `dircli`,
`dircli_phi0` (`--wind-dir`), in the same loop.

Code changes for this run:
- aero_id: Estimator mode `direction`. It is used with `--wind-mode direction` (the firmware estimate) or with
  `--wind-dir FROM_DEG` (a given direction). The coarse grid's Gram matrices are built live after the direction
  lock. `selftest.py` checks that this matches a rebuild from the buffer, that the onboard lock happens, and
  that the mode falls back to the global search.
- `tailsitter_id/global_phi.py`: `fit()` and `fit_global_phi()` take `fixed_phi`. It sets
  `sqrtphi` and excludes it from the fit.
- `aeroModelComparison.py`: adds `--fixed-phi`. With it, FFAero uses `fit_phi=False` with
  `phi0` set to that value. The script now prints the fit times.
- aero_id needs no change, because `--phi-grid 0` fixes phi.
