# Competition, Friday 2026-12-11 (William's folder)

**Hand-in:** zip `submit/controller1.mat` + `submit/controller2.mat`, mail to jwuethrich@ethz.ch from the ETH address
**by Fri 11.12. 08:00** (Class 12, slide 6). Late files are not evaluated. Competition 12:15.
The signed declaration of originality is due at the latest just before the competition (slide 5).

| File | What | Bench tested | Role |
|---|---|:--:|---|
| `controller1.mat` | new LQGI design, du_nom -26.7, w_nom 92 | **no** | try to win |
| `controller2.mat` | = C (c16W), run 0072 | yes, J 222, min 73 rad/s | safe one |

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
All five runs: speed 2.3-3.0 rad/s RMS (old model up to 8.5), J within 16 %, held-out runs as good as fitted ones.
Forcing k_zeta x1.3 fits worse, x1.7 clearly worse.

## 4. Why controller1
| | controller1 | C (controller2) |
|---|---:|---:|
| sim J, 07.12 profile, without / with noise | 112 / 197 | 200 / 265 (bench 222) |
| delay margin, team `freq_analysis` | 150 ms | 88 ms |
| min \|1+L\| | 0.21 | 0.31 |
| stable in all 8 linear cases | yes | no |
| stalls in 56 unseen simulated runs | 1 (min 41) | 7 |

Honest limits:
- **Simulation only.** The profiles were new, but the model comes from these same five runs.
- min |1+L| = 0.21 is below the manual's 0.5 (C: 0.31). Throttle path 319 rad/s, still far above the TA's 1-10.
- If the ignition were much stronger than fitted (k_zeta x1.7, rejected by the data), controller1 stalls and C does not.
- A design with sim J about 120 even with noise exists (`alternatives/N4_low_J_NOT_robust.mat`) but has 10 ms delay margin. **Do not submit it.**

## 5. Plan until Friday
1. **Mon/Tue:** send `controller1.mat` to the TAs (zipped) and ask for their simulation and a free bench slot (Tue 08.12 has slots).
   This is the only independent check available.
2. When the official costs arrive, compare with the table in section 1. If the ranking differs, rerun before deciding.
3. **If the bench shows oscillation or a stall, or you get no check and do not want the risk:** submit C as controller1 and
   E (`M3 Controller/Testbench_0712/E_...mat`) as controller2. Both ran on the engine.
4. **Thu evening:** zip, send, and sign the declaration.
Bonus: it needs a working controller on the bench (slide 5); C to E ran the full profile.

## Files
`make_results.m` reproduces section 1, the sim check and the figures · `tools/` simulator, cost, scoring ·
`data/calibration.mat` · `submit/` · `alternatives/` · `figures/`.
The search itself was run interactively and is not saved as a script; the chosen matrices are the result.
