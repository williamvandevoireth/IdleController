# Competition, Friday 2026-12-11 (William's folder): final state

## 0. Result (competition 11.12, team = group B)
Submitted: `submit/controller1.mat` (new LQGI design, simulation only) and `submit/controller2.mat` (= D, c21, bench run 0073).
Copies in `../Best candidates/`.

| | controller1 | controller2 (D) |
|---|---:|---:|
| **competition cost J (official)** | **279.6** | **275.8** |
| our prediction (calibrated model + noise, 07.12 profile) | 185 | 345 |
| bench 07.12 (own J from the recording) | not run | 295 |

**Rank 14 of 14** (best of the two counts: 275.8). Winner group A 117.9; ranks 2-9 between 120 and 145.
Everything is on the TAs' sheet; we have no recording of the competition run, so the split tracking / throttle is unknown.

What this says (the first two points are measured, the rest is inferred and not checked):
- **D did what the bench said** (275.8 vs 295 on 07.12). The cost scale of our own J matches the official one.
- **controller1 was 51 % worse than our model predicted** (279.6 vs 185). It is the only file that never ran on the engine.
  The model was calibrated on five low-gain controllers; controller1 has much higher gains above 10 rad/s
  (ignition |C| +13 dB at 20-50 rad/s, see `figures/freq_1210/`), a region the calibration data never excited.
  Most likely its throttle movement and/or ignition jitter on the real noise cost far more than simulated.
- **Both our files were far from the field (about 2x the winners).** Our designs all carry a large ignition reserve
  (du_nom -28 / -35 degCA), and the cost multiplies the tracking term by k_max = (1/(1-k_zeta*du_nom^2))^2.5:
  1.64 at -27.7, 2.32 at -35, but only 1.06 at -10 and 1.28 at -20 (manual p. 39). Groups with a small reserve start with a
  much smaller multiplier. Together with the slow throttle loop of D this probably explains most of the gap (inferred).
- Lessons: (1) a controller that has not run on the bench should not be trusted to within 50 % from a model calibrated on
  other controllers; (2) the ignition reserve is the biggest single lever on J; (3) the 06.12 rule set (wc < 4, mu >= 0.5
  everywhere) pushed us to slow designs that the other groups evidently did not need.

## 1. Bench session 07.12 (runs 0070-0074 = A-E)
Assignment verified: each controller reproduces its logged ignition within 0.01 degCA. No stall in any run.
J is computed from the recordings (manual p. 39, throttle = `cont_out`); the TA's official values are still missing.

| Run | Ctrl | du_nom | k_max^2.5 | J | tracking | throttle | RMSE rad/s |
|---|---|---:|---:|---:|---:|---:|---:|
| 0070 | A c20 | -45 | 4.95 | 671 | 587 | 84 | 7.7 |
| 0071 | B c19 | -45 | 4.95 | 886 | 870 | 15 | 10.6 |
| 0072 | C c16W | -32 | 2.01 | **222** | 141 | 81 | 6.2 |
| 0073 | D c21 | -35 | 2.32 | 295 | 271 | 24 | 8.0 |
| 0074 | E c20W | -28 | 1.69 | 271 | 147 | 125 | 7.3 |

- **A and B lose because of du_nom = -45**: the tracking error is multiplied by 4.95. They are also slow.
- **C and E**: throttle and ignition oscillate together at 8.7 rad/s. Their throttle path has gain 1 only at 657 / 1017 rad/s
  (it is in the file names), far above the 1-10 rad/s of Class 11 slide 6. That is the "much higher than 100 rad/s".
- Throttle movement is the smaller part of J except in E. Tracking dominates.

## 2. The possible model bug (TA)
- Checked: delays, Willans torque, manifold, throttle flow and switch, load torque, ECU sign convention. **No equation or wiring error found.**
  The ECU throttle equals our computed command plus a constant (integrator value at the start of the recording).
- Air path is right (measured/modeled throttle flow 0.995 +- 0.013). Load power is right (U*I step 1068 W, P_l 1105 W).
- The **torque side is off**: without load the engine needs up to 0.7 % more throttle than modeled; with load at 125-160 rad/s up to 0.8 % less.
- So it is a parameter mismatch as far as checked. It does not rule out a bug in a part not listed here. Ask the TA what they saw.

## 3. Calibrated model
`tools/simcl.m` (60 ms per 120 s run), fitted in closed loop on runs 0070, 0072, 0074; **0071 and 0073 held out**.
Fit: beta0 12.4 Nm, efficiency x0.88, load torque x0.84, k_zeta x0.84, Theta 0.165, Vm 3.0e-3, ignition delay +1.13 rev,
friction slope -0.039 Nm s/rad. These are effective values, not physical ones.
All five runs: speed 2.3-3.0 rad/s RMS, J within 16 %, held-out runs as good as fitted ones.
For comparison (`compare_model_engine_0712.m`): the plain ParID model gives 3.0-3.8 rad/s and J within 20 %, but a minimum speed
up to 23 rad/s too low; the 06.12 setting (k_zeta x1.6) gave up to 8.5 rad/s. The calibration is a moderate gain over ParID.
Forcing k_zeta x1.3 fits worse, x1.7 clearly worse.

## 4. Noise model and the two files
`tools/noisegen.m`: one new random value per revolution, torque 1.18 Nm and ignition scatter 2.1 degCA (speed noise fitted to about 0),
fitted on runs 0070/0072/0074. Simulated throttle cost is then within 16 % of the engine on all five runs (0071, 0073 unseen).
Simulated J is 8-22 % above the engine's. E's ripple is still underestimated (0.90 vs 1.22 rad/s).

| with noise | controller1 | D (controller2) | C |
|---|---:|---:|---:|
| sim J, 07.12 profile (bench) | 185 | 345 (295) | 243 (222) |
| unseen runs: median J / stalls of 56 | 181 / 0 | 327 / 20 | 234 / 8 |
| delay margin / min \|1+L\| | 130 ms / 0.21 | 45 ms / 0.21 | 88 ms / 0.31 |

- **controller1 is simulation only.** min |1+L| = 0.21 is below the manual's 0.5; throttle path 363 rad/s, ignition 922.
- **D as safe file:** it ran the full profile and the TA called it the most robust. The simulation disagrees: it stalls D in stress
  variants more often than C, and C had the lower bench J. Alternative: `alternatives/C_c16W_bench_run0072.mat`.

## 5. Last checks on 10.12 (before the hand-in)
- `plot_engine_vs_noise_0712.m`: engine vs calibrated model + noise, A-E, with the difference. Mean difference ~0, RMS 2.7-3.3 rad/s
  (mostly two independent noise realisations), model oscillates more at 84 rad/s with load.
- `opt_noise_1210.m`: 40 min search (2544 designs) on model + noise with gate min|1+L| >= 0.3 and delay margin >= 100 ms.
  Best: unseen J ~820, 0 stalls, mu 0.53 -> **far worse than controller1 (174)**; nothing replaced. Result `data/opt_noise_1210.mat`,
  candidate `alternatives/opt1210_best.mat`.
- `plot_controller1.m`: controller1 vs C and D on the 07.12 profile and 4 unseen profiles. Frequency analysis in `figures/freq_1210/`:
  controller1 mu 0.58-0.67 without load, 0.21-0.47 with load, delay margin >= 130 ms, crossover up to 8.4 rad/s.
  C is linearly unstable at 70 rad/s + 1200 W; D is stable everywhere but has 45 ms delay margin.
- Load step at constant speed (`figures/loadstep_70_80_90.png`): with an instant 1150 W step all three stall at 70-80 rad/s;
  controller1 survives from 90 rad/s, C and D from about 100.

## 6. Live test on the calibrated bench model
`run_live_bench.m` -> `live_bench.m`: same window as `M3 Controller/_Testing/run_live.m`, but the plant is `tools/bench_step.m`
(simcl step by step: identical output without noise, checked), per-revolution noise, ignition -50..0, and a **load model fitted on
24 recorded switch-on events** (`data/load_events.mat`): 0.08 s dead time, then >= 100 rad/s ~1160 W with tau 0.11 s, at ~77 rad/s
~960 W with tau ~1 s. Replaying the 07.12 runs with this load model: lowest speed within 0.8-3.7 rad/s of the engine (recorded P_l:
0.8-5.7), J within 16 %. Below 75 rad/s there is no load data (held constant, assumption). The old window (ParID model, instant
1200 W, ignition limit -30) needs about 110 rad/s to survive a load step; the new one about 85, like the engine on 07.12.

## Files
`make_results.m` reproduces section 1 · `compare_model_engine_0712.m`, `plot_bench_0712.m`, `plot_engine_vs_noise_0712.m`,
`plot_controller1.m`, `opt_noise_1210.m` · `run_live_bench.m` / `live_bench.m` · `tools/` simulator (`simcl`, `bench_step`),
cost, scoring, noise · `data/` calibration, load events, search results · `submit/` the two handed-in files ·
`alternatives/` other candidates (C, opt1210_best, ...) · `figures/`.
