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

Code changes for this run:
- `tailsitter_id/global_phi.py`: `fit()` and `fit_global_phi()` take `fixed_phi`. It sets
  `sqrtphi` and excludes it from the fit.
- `aeroModelComparison.py`: adds `--fixed-phi`. With it, FFAero uses `fit_phi=False` with
  `phi0` set to that value. The script now prints the fit times.
- aero_id needs no change, because `--phi-grid 0` fixes phi.
