# Test bench session, Mon 2026-11-30, 14:00 (20 min, up to 5 controllers)

**Bring `controller1` to `controller5`. `controller6` is the spare.** All six are LQGI controllers.

| File | Made by | Number until the final renaming |
|---|---|---|
| `controller1.mat` | new design of 2026-11-29 (made with Claude in William's session) | 1 |
| `controller2.mat` | new design of 2026-11-29 (same) | 2 |
| `controller3.mat` | Jérémie (copy of `Jeremie/controller1_Jeremie.mat`) | 4 |
| `controller4.mat` | William (copy of `William/controller2_William.mat`) | 5 |
| `controller5.mat` | Leon (copy of `Leon/controller1.mat`; **not** the same as this folder's `controller1.mat`) | 6 |
| `controller6.mat` | new design of 2026-11-29 (same as 1 and 2); **spare** | 3 |

The numbers below are the **new** ones. The commit `11d6a01` and older messages use the old ones.

**Run order: 2 → 1 → 3 → 4 → 5**

## `controller7`: improved version of William's `controller4` (optional, not yet in the run set)
Same design as `controller4` except a slower observer, `qobs` 1e-5 instead of 1e-6 (rebuilt with `lqgi_design.m` and the analytic
linearization, which at 1e-6 reproduces `controller4` to about 1 %). Simulation, checked on profiles not used in the search:

| | `controller4` | `controller7` |
|---|---:|---:|
| J standard (Simulink, seeds 1-5) | 899 | **712** |
| J `robust_test` (throttle part) | 1160 (980) | **885 (698)** |
| `robust_test` stalls (11) | 2: lag (43), V_m ×1.5 | 2: lag (**35**), V_m ×1.5 |
| 18 stress cases, stalls with clamp −15 or −40 / no clamp | 3 / 15 | 3 / **7** |
| 200 → 70 without load, clamp −40 / −15 | 70 / 69 | 70 / 69 |
| random profiles with 1.4 kW: min speed, clamp −40 / −15 | 45 / 42 | **20 / 20 (worse)** |
| lowest reference surviving a load step, 1.2 / 1.4 kW, clamp −40 | **86 / 92** | 88 / 94 |
| μ / delay margin | 0.80 / 171 ms | 0.78 / 168 ms |
| throttle gain at 100 rad/s, noise-only J (linear) | 0.51 %/(rad/s), 496 | **0.34, 323** |

To use it, run it **instead of** `controller4` (4th step).

## Ask the TA BEFORE the first run
1. **What is the lower limit of Δu_ζ on the ECU?** No slide gives it: class 9 slide 4 gives −40 … −10 °CA as the range for the
   *nominal* value, slide 8 calls the range of Δu_ζ "Δu_ζ,nom … 0", slide 12 only states the clamp Δu_ζ ≤ 0.
   Simulated stalls out of 18 stress cases (our set, including the extra cases), by lower limit:

   | File | limit = Δu_ζ,nom | limit −40 | no limit |
   |---|:--:|:--:|:--:|
   | 1 | 3 (two of them narrow: 48-49 rad/s) | 1 | 2 |
   | 2 | 2 | 1 | 0 |
   | 3 | 3 | 3 | 2 |
   | 4 | 3 | 3 | **15** |
   | 5 (Leon) | not tested (limit −30: 8) | 7 | not tested |
   | 6 (spare) | 2 | 2 | 1 |

   For files 1-4 and 6, a limit between Δu_ζ,nom and −40 changes J by less than 1 %. **Without any limit** files 1-4 and 6 request −160 to
   −396 °CA in short phases; the quadratic ignition efficiency of the model is not valid there, and `controller4` fails 15 of 18.
2. Is there a stall protection / who aborts, and how long does a restart take?
3. May we get the measurement file of every run (bring a USB stick)?
4. Do the file names `controller1.mat` ... `controller5.mat` work as they are?

## The controllers
J, standard: mean of 5 random profiles in the Simulink bench (`test_controller`, seeds 1-5, ignition clamp −30).
J, robust: `robust_test` (10 profiles, more noise). Lower is better. Compare only within a column.

| File | Role | Δu_ζ,nom | ω_nom | J standard | J robust | `robust_test` stalls (11) | Stalls in the extra cases | What its run tells us |
|---|---|---:|---:|---:|---:|:--:|---|---|
| `controller1` | balanced, large linear margin | −27 | 79 | 680 | 866 | 0 | lag + V_m (clamp −40); more at clamp = Δu_ζ,nom | reference run |
| `controller2` | safest in the hard tests | −27.75 | 79 | 762 | 979 | 0 | lag + V_m; down-step + load (46-48, passes at clamp −40) | safe first run |
| `controller3` | low J, higher risk (Jérémie) | −30 | 90 | 459 | 534 | 0 | lag + V_m; down-step + load; **dead ignition** | is the ignition path real? |
| `controller4` | mild ignition (William) | −15 | 70 | 899 | 1160 | **2** (lag, V_m ×1.5) | lag + V_m | does the engine dislike large retard? |
| `controller5` | lowest J, **least robust** (Leon) | −15 | 100 | 436 ¹ | 528 | **4** (lag 20, V_m ×1.5 20, Θ −15 % 35, α₁ −20 % 41 rad/s) | at clamp −40: 7 of 18 in total, incl. dead ignition (47) and down-step + load | is a low J possible with only −15°? |
| `controller6` (spare) | middle | −29.25 | 87 | 523 | 632 | 0 | lag + V_m; down-step + load | cost saving without relying fully on the ignition |

¹ Seeds 1-3 re-run in Simulink; seeds 4-5 taken from Leon's optimizer log.

`controller5` (Leon): μ = 0.40 at 70 rad/s with load (**below the required 0.5**), PM 24°; highest crossover 5.6 rad/s (lowest of all).
It was **not** run through the load-step, 1.4 kW, ramp or second-noise tests, and is not in `freq_figures/`.

Extra cases (not in `robust_test`): ignition with no effect, throttle lag together with V_m ×1.5, and a 190 → 90 rad/s step with the
load switched on about 1 s later (actuators saturate, the integrator winds up; the ECU diagram shows no anti-windup).
"lag + V_m" = throttle lag together with V_m ×1.5.

A search that put robustness first (550 designs, 2026-11-29) found nothing more robust than `controller2`.

## Run order and decisions
Plan about 3 min per controller and keep 5 min spare. **If time runs short, 2, 1 and 3 matter most.**

| Step | Run | Then |
|---|---|---|
| 1st | `controller2` | runs cleanly → continue. Rough running or misfire → suspect the retard, run `controller4` next |
| 2nd | `controller1` | about as expected → continue. Unexpected dips or oscillation → run `controller4` before `controller3` |
| 3rd | `controller3` | |
| 4th | `controller4` | falls far more than predicted after a load or throttle change → **skip `controller5`** |
| 5th | `controller5` | only if the earlier runs show no unexpected dips or oscillation; stop early if the speed keeps falling |

Abort a run (suggested limits, not from the manual): speed below 60 rad/s while not recovering, an oscillation that grows over
2-3 periods, audible misfire, or the TA says stop.

`Leon/controller1.mat` and `TestBench_3011/controller1.mat` are **different** controllers.

The speed profile differs in every session: **do not retune to the profile we see**.

## WARNING: large, sudden downward steps of the reference
Single reference steps down to 70 rad/s **without load** (simulation, noise ×1.5). Lowest speed in rad/s, ignition limit −40:

| File | from 130 | from 170 | from 200 |
|---|:--:|:--:|:--:|
| 1 | 67 | 65 | 62 |
| 2 | 65 | 62 | 57 |
| 3 | 58 | **40** | **33** |
| 4 | 70 | 70 | 70 |
| 5 | 62 | 52 | **37** |
| 6 (spare) | 60 | **44** | **38** |

Bold = below the 50 rad/s stall limit. With the limit at Δu_ζ,nom, files 3 and 6 are worse (down to 20 and 27 rad/s from 200),
and file 5 (limit −15) falls to 58 / **42** / **20**.
Switching a controller on while the engine runs at 200 rad/s with reference 94 is the same event (file 3: 46, file 6: 50, limit =
Δu_ζ,nom). In the simulated start-up cases from 150 rad/s or lower there was no problem (file 5 not tested).
**At the bench:** engage the controller at idle speed, and be ready to abort `controller3` and `controller5` on a large downward step.
With a load step, no tested file survives below a reference of about 82-92 rad/s.

**Ramps remove most of the problem** (files 1-4 and 6; file 5 not tested). 200 → 70 as a ramp, limit −40: at 100 rad/s per second
or slower they stay at 69 rad/s or higher (limit = Δu_ζ,nom: 64 or higher).
**If the profile is shown beforehand**, look for large, sudden downward steps, and simulate it (about 3 s per file):
`test_controller({...files...}, scenario="custom", t_ref=[...], w_vals=[...], load_on=[start end; ...])` (the load times are a guess).

## Further gap tests (simulation)
| File | lowest reference surviving a load step, 1.2 / 1.4 kW | random profiles with 1.4 kW: min speed (limit −40 / Δu_ζ,nom) | J with the noise of `studentId_0003` (limit −40) |
|---|:--:|:--:|:--:|
| 1 | 84 / 88 | 52 / **42** | 1001 |
| 2 | 82 / 86 | 56 / 51 | 1068 |
| 3 | 84 / 90 | **46** / **20** | 498 |
| 4 | 86-88 / 92 | **45** / **42** | 1336 |
| 6 (spare) | 82-84 / 88 | **49** / **42** | 608 |

The recorded load is 1.10-1.16 kW (median, in the three recordings with load; peaks about 1.39 kW). With noise from this second
recording (about 1.8 times the standard deviation of the first) the J ranking of these five is unchanged: 3, 6, 1, 2, 4.

## Check of the frequency analysis against the nonlinear model (fast MATLAB copy of the bench)
* Sine on the reference, 0.3-15 rad/s, at 140 (no load), 100 (1.2 kW) and 80 rad/s (no load), files 1-4 and 6, no noise, no lower
  ignition limit: reference → speed and reference → throttle agree within 0.1 dB and 1.3° (about 0.9° of it at 15 rad/s is the
  bench's extra 1 ms delay).
* Delay margin at 100 rad/s with load (extra dead time on both actuators): within 1 % (about 148 / 136 / 112 / 201 / 120 ms for
  files 1 / 2 / 3 / 4 / 6).
This confirms that the linear analysis matches the **model**. It says nothing about how well the model matches the engine.

## Notes per run (fill in at the bench)
| File | stall? | lowest speed after a load step | oscillation? | throttle jitter | ignition at the clamp? | remarks |
|---|---|---|---|---|---|---|
| 2 | | | | | | |
| 1 | | | | | | |
| 3 | | | | | | |
| 4 | | | | | | |
| 5 | | | | | | |

## After the session (this is the external check; everything above is simulation)
- Compute J from each recording: ∫(0.2·k_max^2.5·|ω − ω_ref| + |du_α/dt|) dt. Compare the **ranking** with the table (profiles differ
  between runs if the TA changes them, so also compare J on comparable segments).
- Compare the measured speed-noise spectrum and throttle jitter with `freq_analysis(..., plots="noise")`.
- These are the **first recordings with du_ign ≠ 0**: use them to check the ignition-to-torque path (k_ζ), then rerun the designs.
- Choose the two controllers to submit from the bench results.

## How far to trust the numbers
- Simulation only. The identified model is off by about 10 rad/s on `studentId_0003`, and the load is not validated below about 129 rad/s.
- Load 1.2 kW unless stated; no controller survives a load step at 70 rad/s in this model.
- All crossovers are above the manual's hint of 4 rad/s (p. 33): 5.6-8.7 rad/s.
- Parameters of controllers 1, 2 and 6 come from a computer search against these simulated tests (about 900 random designs plus local
  refinement), then checked on random profiles not used in the search, and in the Simulink bench. The stress cases themselves were
  part of the search targets, so passing them is not independent evidence.

## Files
`build_testbench_set.m` rebuilds controller1-4 and controller6, not `controller5.mat` (uses `lqgi_design.m` and
`../_Testing/linplant.m`).
`freq_figures/` holds the controller Bode, comparison and noise-path figures of controller1-5 and controller7 (current numbering).
