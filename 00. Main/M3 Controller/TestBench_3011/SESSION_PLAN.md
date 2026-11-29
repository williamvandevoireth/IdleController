# Test bench session, Mon 2026-11-30, 14:00 (20 min, up to 5 controllers)

## Ask the TA BEFORE the first run
1. **What is the lower limit of Δu_ζ on the ECU?** No slide gives it: class 9 slide 4 gives −40 … −10 °CA as the range for the
   *nominal* value, slide 8 calls the range of Δu_ζ "Δu_ζ,nom … 0", slide 12 only states the clamp Δu_ζ ≤ 0.
   Simulated stalls out of 18 stress cases (my set, including the extra cases), by lower limit:

   | File | limit = Δu_ζ,nom | limit −40 | no limit |
   |---|:--:|:--:|:--:|
   | 1 | 3 (two of them narrow: 48-49 rad/s) | 1 | 2 |
   | 2 | 2 | 1 | 0 |
   | 3 | 2 | 2 | 1 |
   | 4 | 3 | 3 | 2 |
   | 5 | 3 | 3 | **15** |

   A limit between Δu_ζ,nom and −40 changes J by less than 1 % for all five. **Without any limit** the controllers request −160 to −396 °CA
   in short phases; the quadratic ignition efficiency of the model is not valid there, and `controller5` fails 15 of 18.
2. Is there a stall protection / who aborts, and how long does a restart take?
3. May we get the measurement file of every run (bring a USB stick)?

## WARNING (found 2026-11-29 in the evening): large downward steps of the reference
Single reference steps down to 70 rad/s **without load** (simulation, noise ×1.5). Lowest speed in rad/s, ignition limit −40:

| File | from 130 | from 170 | from 200 |
|---|:--:|:--:|:--:|
| 1 | 67 | 65 | 62 |
| 2 | 65 | 62 | 57 |
| 3 | 60 | **44** | **38** |
| 4 | 58 | **40** | **33** |
| 5 | 70 | 70 | 70 |

Bold = below the 50 rad/s stall limit. With the limit at Δu_ζ,nom, files 3 and 4 are worse (down to 27 and 20 rad/s from 200).
Switching a controller on while the engine runs at 200 rad/s with reference 94 is the same event (file 4: 46, file 3: 50, limit =
Δu_ζ,nom). In the simulated start-up cases from 150 rad/s or lower there was no problem.
**At the bench:** engage the controller at idle speed, and be ready to abort files 3 and 4 on a large downward step.
With a load step, no file survives below a reference of about 82-92 rad/s.

**Ramps remove most of the problem.** 200 → 70 as a ramp, limit −40: at 100 rad/s per second or slower every file stays at 69 rad/s
or higher (limit = Δu_ζ,nom: 64 or higher). Only steps or very fast ramps are critical for files 3 and 4.
**If the profile is shown beforehand**, look for large, sudden downward steps, and simulate it (about 3 s per file):
`test_controller({...5 files...}, scenario="custom", t_ref=[...], w_vals=[...], load_on=[start end; ...])` (the load times are a guess).

## Further gap tests (2026-11-29, simulation)
| File | lowest reference surviving a load step, 1.2 / 1.4 kW | random profiles with 1.4 kW: min speed (limit −40 / Δu_ζ,nom) | J with the noise of `studentId_0003` (limit −40) |
|---|:--:|:--:|:--:|
| 1 | 84 / 88 | 52 / **42** | 1001 |
| 2 | 82 / 86 | 56 / 51 | 1068 |
| 3 | 82-84 / 88 | **49** / **42** | 608 |
| 4 | 84 / 90 | **46** / **20** | 498 |
| 5 | 86-88 / 92 | **45** / **42** | 1336 |

The recorded load is 1.10-1.16 kW (median, in the three recordings with load; peaks about 1.39 kW). With noise from this second
recording (about 1.8 times the standard deviation of the first) the J ranking is unchanged: 4, 3, 1, 2, 5.

## Check of the frequency analysis against the nonlinear model (fast MATLAB copy of the bench)
* Sine on the reference, 0.3-15 rad/s, at 140 (no load), 100 (1.2 kW) and 80 rad/s (no load), all five files, no noise, no lower
  ignition limit: reference → speed and reference → throttle agree within 0.1 dB and 1.3° (about 0.9° of it at 15 rad/s is the
  bench's extra 1 ms delay).
* Delay margin at 100 rad/s with load (extra dead time on both actuators): within 1 % for all five
  (about 148 / 136 / 120 / 112 / 201 ms for files 1-5).
This confirms that the linear analysis matches the **model**. It says nothing about how well the model matches the engine.
These tests were not part of `robust_test` or of the J table below (references there are at least 90 rad/s).

## The five controllers
J: mean of 5 random profiles in the Simulink bench (`test_controller`, seeds 1-5, ignition clamp −30). Lower is better.

| File | Role | Δu_ζ,nom | ω_nom | J | `robust_test` stalls (11) | Stalls in the extra cases | What its run tells us |
|---|---|---:|---:|---:|:--:|---|---|
| `controller1.mat` | safe, balanced | −27 | 79 | 680 | 0 | lag + 1.5·V_m together | reference run |
| `controller2.mat` | works without ignition | −27.75 | 79 | 762 | 0 | lag + V_m; down-step + load at clamp −30 (48 rad/s) | fallback if the ignition is not as modelled |
| `controller3.mat` | middle | −29.25 | 87 | 523 | 0 | lag + V_m; down-step + load | cost saving without relying fully on the ignition |
| `controller4.mat` | aggressive (= Jeremie) | −30 | 90 | 459 | 0 | lag + V_m; down-step + load; **dead ignition** | is the ignition path real? |
| `controller5.mat` | mild ignition (= William c2) | −15 | 70 | 899 | 2 (lag, V_m ×1.5) | lag + V_m | does the engine dislike large retard? |

Extra cases (not in `robust_test`): ignition with no effect, throttle lag together with V_m ×1.5, and a 190 → 90 rad/s step with the
load switched on about 1 s later (actuators saturate, the integrator winds up; the ECU diagram shows no anti-windup).

## Run order and decisions
Plan about 3 min per controller and keep 5 min spare. **If time runs short, 1, 3 and 4 matter most.**

| # | Run | Then |
|---|---|---|
| 1 | `controller1` | runs cleanly → #2. Rough running or misfire → suspect the retard, run `controller5` next |
| 2 | `controller3` | about as good as or better than 1 → #3. Clearly worse than 1 → skip 4, run `controller2` |
| 3 | `controller4` | |
| 4 | `controller2` | |
| 5 | `controller5` | |

Abort a run (suggested limits, not from the manual): speed below 60 rad/s while not recovering, an oscillation that grows over
2-3 periods, audible misfire, or the TA says stop.

The speed profile differs in every session: **do not retune to the profile we see**. If it has large down-steps while the load
switches, watch controllers 3 and 4 there.

## Notes per run (fill in at the bench)
| File | stall? | lowest speed after a load step | oscillation? | throttle jitter | ignition at the clamp? | remarks |
|---|---|---|---|---|---|---|
| 1 | | | | | | |
| 3 | | | | | | |
| 4 | | | | | | |
| 2 | | | | | | |
| 5 | | | | | | |

## After the session (this is the external check; everything above is simulation)
- Compute J from each recording: ∫(0.2·k_max^2.5·|ω − ω_ref| + |du_α/dt|) dt. Compare the **ranking** with the table (profiles differ
  between runs if the TA changes them, so also compare J on comparable segments).
- Compare the measured speed-noise spectrum and throttle jitter with `freq_analysis(..., plots="noise")`.
- These are the **first recordings with du_ign ≠ 0**: use them to check the ignition-to-torque path (k_ζ), then rerun the designs.
- Choose the two controllers to submit from the bench results.

## How far to trust the numbers
- Simulation only. The identified model is off by about 10 rad/s on `studentId_0003`, and the load is not validated below about 129 rad/s.
- Load 1.2 kW; no controller survives a load step at 70 rad/s in this model.
- All crossovers are 5.3-8.7 rad/s, above the manual's hint of 4 rad/s (p. 33).
- Parameters of controllers 1-3 come from a computer search against these simulated tests (about 900 random designs plus local
  refinement), then checked on random profiles not used in the search, and in the Simulink bench. The stress cases themselves were
  part of the search targets, so passing them is not independent evidence.

## Files
`build_testbench_set.m` rebuilds controller1-5 (uses `lqgi_design.m` and `../_Testing/linplant.m`).
`freq_figures/` holds the controller Bode, comparison and noise-path figures of all five.
