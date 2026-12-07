# IdleController

**Idle speed control (ISCS) of a 2.5 l, 5-cylinder SI engine** · team project of *Engine Systems* (ETH Zurich, 151-0567-00, Fall 2026)

| | |
|---|---|
| **Course** | Engine Systems, Prof. C. Onder · exercise supervisors G. Fieni, J. Wüthrich · IDSC |
| **Task** | Model the engine, identify its parameters on test-bench data, linearize it, design an LQGI idle speed controller, compete on cost *J* |
| **Tools** | MATLAB / Simulink R2026b (Control System Toolbox for `lqr`, `c2d`, `margin`) |
| **Team** | 3 to 5 people; the exercise gives up to 0.25 grade points, the grade itself is a 30 min oral exam that also covers the exercise |
| **Manual** | `2026_ExerciseInstructionsManual.pdf` (not in this repo). Page numbers below are the printed ones |
| **State** | **2026-12-07** — second bench session done; competition files in `00. Main/M4 Competition/William/` |

> [!IMPORTANT]
> **Competition: send `controller1.mat` + `controller2.mat` (zip) to jwuethrich@ethz.ch by Fri 2026-12-11 08:00.**
> Second bench session (07.12, runs 0070-0074, `M3 Controller/Testbench_0712/`): no stall; best J 222 (c16W).
> Analysis, calibrated model, the two proposed files and the plan: [`00. Main/M4 Competition/William/README.md`](00.%20Main/M4%20Competition/William/README.md).
> William's M3 folder was reorganised (`controllers/`, `tools_1206/`, `plots/`, `notes/`); older paths below that point into `William/` have moved there.

> [!NOTE]
> **First test bench session done (Mon 2026-11-30): five runs, two of them stalled.** What was run, the recordings and the plots are in
> [Test bench session 2026-11-30](#test-bench-session-2026-11-30-m3-controllertestbench_3011results3011) (section 7). Short version: controllers 9 and 8 stalled when the load
> switched on (runs 010 and 012); controllers 2, 12 and 3 survived the full profile (runs 011, 013, 014), but 12 tracks slowly and 3 and 2 oscillate at about 9-11 rad/s.
> The controllers in the test bench set were designed in simulation only; the model is off by about 10 rad/s, and no recording had `du_ign ≠ 0` before this session.
> Limits found in simulation: a load step at a reference below about **82 rad/s** (up to about 90 at 1.2 kW) stalls every controller tested for it, and some controllers stall on a
> **large, sudden drop of the reference** towards 70 rad/s, even without load.

## Contents
1. [Status](#1-status) · 2. [Repository layout](#2-repository-layout) · 3. [Quick start](#3-quick-start) · 4. [Data](#4-data) · 5. [The plant model](#5-the-plant-model) · 6. [Procedure per milestone](#6-procedure-per-milestone) · 7. [Results so far](#7-results-so-far) · 8. [Open items](#8-open-items) · 9. [Reference](#9-reference)

---

## 1. Status

| # | Milestone | Deadline | Status | Where |
|:-:|-----------|----------|:------:|-------|
| 1 | Nonlinear plant model in Simulink | Oct 25 | ✅ done | `M1 Model/models/Engine_Plant.slx` |
| 2 | Parameter identification and validation | Nov 8 | ⚠️ done, error ≈ 10 rad/s | `M2 Identification/` |
| 3 | Normalization, linearization, controller working in simulation | Nov 29 | ⚠️ works in simulation, with the stall limits above | `M3 Controller/` |
| 4 | Controller on the test bench, competition | Dec 10 ¹ | 🔄 first session done Nov 30, results below | `M3 Controller/TestBench_3011/` |

¹ Class 4 said Dec 13, classes 5 and 6 say Dec 10; the class fact sheet lists the competition on Dec 11.

**Test bench** (ML E44, dSpace ECU): model-validation session week of Nov 2 (done, our recordings are `studentId_*`), controller sessions weeks of Nov 30 and Dec 7. Two controllers per team, the lowest cost *J* wins (pizza voucher).
**Our slot: Mon 2026-11-30, 14:00. Up to 5 controllers can be tested in the session** (so test candidates there and pick the two to submit afterwards). The speed profile is given and **differs in every session**, so do not tune to one profile. The TAs also offered to run a controller file in their simulation beforehand (as suggested in the exercise): worth sending one early for feedback.
**Frequency analysis:** the TA recommends it (Bode, Nyquist) as a **study tool to find the best controller**; it is not something to hand in, and there is no numeric criterion (clarified 2026-11-29). See [Frequency analysis](#frequency-analysis-_testingfreq_analysism-run_freqm-linplantm).

**Milestone 3 in detail:** linearization at 140 rad/s and a sweep over 70-200 rad/s are done. Work per person:
- **William** (`M3 Controller/William/`): `LQGI_run_William.m`, two controller files.
- **Jeremie** (`M3 Controller/Jeremie/`): `LQGI_run_Jeremie.m` designs at 90 rad/s with `Δu_ζ,nom = −30 °CA` (the ignition does the fast work, the throttle stays calm), `qobs = 2e-3`, `r₁ = 0.045`, `qw = 52`; it linearizes itself (cached in `LinModels_Jeremie.mat`) and saves `controller1_Jeremie.mat`. He also wrote the stress test `robust_test.m` (now shared in `_Testing/`).
- **Leon** (`M3 Controller/Leon/`): LQR/observer design, the observer-error graph in the live test, `LQGI_run_Leon.m`, the optimizer `LGQI_optimize_Leon.m` and the controller `Leon/controller1.mat` (`Leon/controller1_Leon.mat` is numerically identical to William's controller 1).
- **Test bench set** (`M3 Controller/TestBench_3011/`, 2026-11-29): the candidates for the session, see [Test bench set](#test-bench-set-2026-11-29-m3-controllertestbench_3011). The new designs in it were made with Claude (AI assistant) in William's session. William's controllers of it are copied and renamed in `William/controllers/Controllers_3011/`.

---

## 2. Repository layout

```text
IdleController/
├── ISCSData/                  five recordings (see Data)
├── 00. Main/                  working folders, one per milestone
│   ├── M1 Model/              main.m · ISC_Parameters.m
│   │   └── models/            Engine_Plant.slx
│   ├── M2 Identification/     ParID.m · ParID_bench.m · Validation.m · ident_fit.mat · ident_fit_bench.mat
│   │   └── functions/         costVm.m · costTorque.m
│   ├── M3 Controller/         LinNom_bench.m · LinSweep_bench.m
│   │   │                      LinModel_bench.mat · LinModels_bench.mat
│   │   ├── _Models/           Engine_Plant_Norm.slx · Engine_Plant_SteadyState.slx
│   │   ├── _Testing/          ALL scripts that test a controller (shared, see Quick start)
│   │   │                      run_test.m   EDIT AND RUN: set the controller file(s), reference profile and load at the top, press Run
│   │   │                      run_live.m   EDIT AND RUN: live window with graphs, reference slider, load button (+ random load), tick boxes
│   │   │                      test_controller.m   test_controller('controller1_<Name>.mat') -> cost J, minimum speed, plot;
│   │   │                                          options scenario="comp"|"step"|"custom", seed, w_ref, noise, plot; a cell array of files gives a comparison table
│   │   │                      robust_test.m       stress test: 10 profiles, more noise, throttle lag, 9 parameter variants (2-4 min per controller)
│   │   │                      live_test.m         the live window behind run_live.m
│   │   │                      run_freq.m          EDIT AND RUN: frequency analysis of one or several controllers
│   │   │                      freq_analysis.m     Bode, Nyquist, S/T and noise path of controller files · linplant.m (equilibrium + linear model)
│   │   │                      rename_controllers.m   RUN: pick a folder of controller files; prints wc / KI / ignition / speed of every file and (with `doRename = true`) renames the files after them
│   │   ├── TestBench_3011/    controller1-8.mat, controller16-18.mat · build_testbench_set.m · lqgi_design.m · freq_figures/ · photos/ (bench screens)
│   │   │   ├── Too_high_crossover_frequency/ (controllers 1-8) · Low_crossover_frequency/ (9-13) · Separated_throttle_ignition/ (14-15)
│   │   │   ├── results3011/   recordings of the session (ctrltest_0010-0014.mat), the controllers that were run, run_info.m, plot_results3011.m, plot_compare_full_runs.m, plot_testbench_session.m, plots/
│   │   │   └── Overview/      overview_controllers.m, overview_table.csv, lib/ (fast MATLAB copy of the bench)
│   │   ├── William/           personal folder
│   │   │                      Controllers_3011/   copies of his bench controllers named cNN_du.._w.._th.._ig.._wc.._KI..
│   │   │                      LQGI_run_William.m       design, robustness check, saves the controller file
│   │   │                      controller1_William.mat · controller2_William.mat    competition-format files
│   │   ├── Jeremie/           LQGI_run_Jeremie.m (design at 90 rad/s, −30 °CA)
│   │   │                      controller1_Jeremie.mat · LinModels_Jeremie.mat (cache)
│   │   ├── Leon/              LQR_Controller_Leon.m · Observer_Test_Leon.slx · LQGI_run_Leon.m · LGQI_optimize_Leon.m · controller1.mat (+ other .mat files)
│   │   ├── _Archive/          unused old files (see its README.txt): LinNom.m · Linearization_ISC.m · Bench_run_William.m · Bench_William.slx · Controller_William.slx
│   │   └── _Template/         LQGI_run_Template.m · controller1__Template.mat: copy this folder, rename it to your name, rename the script
│   ├── M4 Competition/        models of the test bench and, later, the competition files
│   │   └── models/            Bench_ISCS.slx (bench of test_controller: controller + limits + Engine_Plant_CL) · Engine_Plant_CL.slx (Engine_Plant + omega_e outport)
│   │                          Bench_Live.slx · Engine_Plant_Live.slx (live window: plant with load inputs and extra outputs) · Observer_Test_Live.slx (Bench_Live plus a parallel copy of the observer, used when a controller has observer data)
└── 01. Throttle Area … 07. Load Torque/    first per-block models, kept for reference
      ThrottleArea · ThrottleAMF · IntakeManifold · AMF_model · Engine_Torque (+ ParID, Modelerror) · EngineInertia · LoadTorque
```

Conventions: in every milestone folder the **scripts you run** (`main`, `ParID`, `run_test`, ...) stay at the top, **functions** go into `functions/` and **Simulink models** into `models/` (in M3 `_Models/`; all controller tests are in `M3 Controller/_Testing/`); the scripts add these folders to the path themselves. Shared folders M1-M3 have one owner; personal work goes into a personal subfolder; one person edits a given `.slx` at a time (Simulink files do not merge). `.slxc` and `slprj/` are git-ignored.

---

## 3. Quick start

### How to test your controller (start here)

Everything is run from MATLAB with the repository folder `00. Main` as the current folder. Replace `<Name>` by your name.

| Step | What you do | Command / file | Time | What a good result looks like |
|:----:|-------------|----------------|------|-------------------------------|
| 0 | Build the workspace (once per MATLAB session; it starts with `clear`) | `main` | seconds | no error |
| 1 | Create your folder (once) | copy `M3 Controller/_Template/` to `M3 Controller/<Name>/`, rename the script to `LQGI_run_<Name>.m` | | |
| 2 | **Design**: change the tuning parameters at the top of your script, then run it | `M3 Controller/<Name>/LQGI_run_<Name>.m` | seconds (minutes if it linearizes itself) | table shows `stable = 1` in all 8 cases and `worst min|1+L| ≥ 0.5`; it saves `controller1_<Name>.mat` and `controller1_<Name>_observer.mat` |
| 3 | **Quick cost test** | `test_controller('controller1_<Name>.mat')` | 3 s | no stall (minimum speed above 50 rad/s); a lower cost *J* is better (reference point: *J* = 680 for `controller1_William`, seed 1) |
| 4 | **Compare** with the others on the same scenario | `test_controller({'controller1_William.mat','controller1_<Name>.mat'})` | 3 s per file | one line per controller; same seed means comparable *J* |
| 5 | **Stress test** | `robust_test('controller1_<Name>.mat')` (`quick=true` for 3 profiles) | 2-4 min | **0 stalls** in the table (stall = speed below 50 rad/s) and a low mean *J* |
| 6 | **Look at it live** | set `ctrlFile` in `M3 Controller/_Testing/run_live.m`, press Run | as long as you like | speed follows the reference slider; after a load step the speed recovers without stalling; throttle trace is not too noisy |
| 7 | **Frequency analysis** (study tool, recommended by the TA; not handed in) | `freq_analysis({'controller1_William.mat','controller1_<Name>.mat'})` or edit and run `_Testing/run_freq.m` | seconds | every operating point stable with μ ≥ 0.5; compare crossover, delay margin and the noise-to-throttle gain (see below) |
| 8 | **Test bench, then submit** | session files: `TestBench_3011/`; afterwards copy the two chosen files to `controller1.mat` and `controller2.mat` | | choose the two from the bench results |

Notes:
- Several folders contain a file called `controller1.mat`. **Give the full path** when you test one.
- All test scripts are in `M3 Controller/_Testing/`; the scripts add every folder they need to the path themselves, so you only need `main` and the commands above. A bare file name (`'controller1_<Name>.mat'`) is found in any personal folder of `M3 Controller`.
- Other options of `test_controller`: `seed=2` (other random profile), `scenario="step", w_ref=140` (constant reference with five load steps), `noise=false`, `w_low=100`. Use the **same scenario and seed** whenever you compare numbers.
- `run_test.m` does the same as step 3-4 with the settings at the top of the file (press Run instead of typing).
- The observer graph in step 6 only appears if `controller1_<Name>_observer.mat` is next to the controller file. The template saves it; if your own design script does not, copy the three lines at the end of `LQGI_run_Template.m`.
- Cost *J*, stall and the bench conventions are explained in section 7 (*Closed loop on the nonlinear plant*).
- A controller qualifies for submission if it never stalls in step 5; among those, the lowest mean *J* (proposal of the team, 2026-11-23).
- Rules for the shared repository: edit only your own folder, one person per `.slx` file, commit and push your design script and `.mat` files, and pull before you run anything (files get moved).

### Setup and run order of all scripts

1. Make the repository the current folder in MATLAB. The main scripts add the four milestone folders to the path themselves:
   `ParID*.m`, `Validation.m`, `LinNom_bench.m`, `LinSweep_bench.m`, `LQGI_run_<Name>.m`, `run_test.m`, `run_live.m`, `main.m` (and the functions `test_controller`, `live_test`).
   `M3 Controller/Leon/LQR_Controller_Leon.m` has no path line, so run `main` first.
2. `main` builds the workspace and **starts with `clear`**. It creates the structs `constants`, `ident` (initial guesses), `init`, `limits`, `simcfg`, `data`.
   `data_name` in `main.m` selects the recording (default `studentId_0003`). `data.meas.T_a.signals.values` etc. are read by the From-Workspace blocks of the plant.
3. Run order:

| Step | Script | Writes | Duration |
|------|--------|--------|----------|
| Identification | `M2 Identification/ParID_bench.m` | `ident_fit_bench.mat` | about 20 min |
| Validation | `M2 Identification/Validation.m` | nothing (table and plots) | about 1 min |
| Linearization at one point | `M3 Controller/LinNom_bench.m` | `LinModel_bench.mat` | short |
| Linearization sweep | `M3 Controller/LinSweep_bench.m` | `LinModels_bench.mat` | short |
| Controller design | `M3 Controller/William/LQGI_run_William.m` (set `ctrl = 1` or `2`) | `William/controller1_William.mat` or `controller2_William.mat` | seconds |
| Closed-loop test of **any** controller file | `M3 Controller/_Testing/run_test.m` (edit the settings at the top, press Run) or `test_controller('controller1_Leon.mat')` | nothing (cost *J*, minimum speed, plot) | about 3 s |

**Live test with sliders** (`M3 Controller/_Testing/run_live.m`): set `ctrlFile` at the top and press Run. If the controller comes with observer data (`<name>_observer.mat`, written by `_Template/LQGI_run_Template.m`), the window also shows the **observer error** `ω_e,obs − ω_e,meas`; without it the plain bench is used. One window opens, runs the nonlinear plant in real time and has
a **reference-speed slider** (the controller sets throttle and ignition by itself), a **Load button** (1.2 kW on/off) and **Random load**, plus tick boxes for what the graphs show
(speed, reference, speed error, throttle, ignition, manifold pressure, engine torque, load torque, air mass flows, load power). It also uses the recorded measurement noise. Close the window to stop.

**Your own controller:** see [How to test your controller](#how-to-test-your-controller-start-here) above.

### Frequency analysis (`_Testing/freq_analysis.m`, `run_freq.m`, `linplant.m`)

Analyses the **discrete matrices of the controller file** against the engine linearized at 70/100/140/200 rad/s with load off and on. `linplant.m` computes the equilibrium (the loaded one when the load is on) and the linear model analytically; compared with `LinModels_bench.mat` it differs by < 0.1 % at 100-200 rad/s and about 1 % at 70 rad/s (where the `linmod` runs had not settled).

| Figure (`plots=`) | Question it answers |
|---|---|
| `controller` | Bode of C: which actuator acts in which frequency range; how strongly does it rely on the ignition? |
| `loop` | Bode of L = P·C: crossover (manual hint ≤ 4 rad/s) and phase |
| `nyquist` | Distance to −1, circle μ = 0.5. At 70 rad/s with load the plant has **two unstable poles** (`P_unst` column), so stability needs two counter-clockwise encirclements |
| `sens` | S (load → speed), T (reference and noise → speed) |
| `noise` | Spectrum of the recorded bench noise next to C·S: why the throttle jitters |
| `compare` | All controllers at one operating point |

Checked against the nonlinear model (2026-11-29, five controllers of `TestBench_3011`): sine responses at 0.3-15 rad/s agree within 0.1 dB and 1.3°, delay margins within 1 %. This verifies the analysis against the model, not the model against the engine.

What the numbers do and do not tell (checked on 363 LQGI designs simulated on the nonlinear plant, 2026-11-29):
- The noise-weighted gain from speed noise to throttle **predicts the throttle part of J** (rank correlation 0.79). The recorded noise peaks at 20-50 rad/s: keep |C_th·S| low there. The column `J_act lin` of `freq_analysis` is the noise-only part of J (it ignores reference steps, load steps and limits, so it is lower than the simulated value).
- A large μ or delay margin does **not** protect against a stall: stalls come from actuator limits and integrator wind-up (the ECU has no anti-windup, class 9 slide 12), which a linear analysis cannot see. Always also run the time-domain tests.

`test_controller` writes no files and does not clear your workspace. Convention it assumes (inferred from manual Fig. 2.15): controller input = `(ω_ref − ω_e)/ISCS_Ty`, plant input = `ISCS_Tu·(1 + controller output)`.

`ParID.m` and `Validation.m` are the earlier version (fit on `studentId_0002`, result `ident_fit.mat`); the `*_bench` versions feed the linearization.

---

## 4. Data

`ISCSData/`, sampled at 1 kHz. Each file holds a struct `meas`; every signal is `meas.<name>.time` and `meas.<name>.signals.values` ("struct with time", used by the From-Workspace blocks).

| File | Length | Content | Origin |
|------|-------:|---------|--------|
| `quasistatic_0001` | 200 s | slow throttle ramp, no load: static identification | course |
| `dynamic_0002` | 80 s | throttle steps, load 26 % of the time | course |
| `dynamic_0003` | 70 s | throttle steps, load 29 % of the time | course |
| `studentId_0002` | 120 s | throttle staircase, no load, 72-258 rad/s | **our bench, 2026-11-02** |
| `studentId_0003` | 120 s | dynamic, load steps ≈ 1.2 kW, 40 % on, 67-260 rad/s | **our bench, 2026-11-02** |

| Signal | Meaning | Unit |
|--------|---------|------|
| `omega_e` · `omega_e_desired` | engine speed · bench reference speed | rad/s |
| `p_m` · `p_a` · `p_e` | intake manifold · ambient · exhaust pressure | Pa |
| `T_m` · `T_a` | intake manifold · ambient temperature | K |
| `m_dot_alpha` | air mass flow through the throttle | kg/s |
| `u_alpha` · `du_ign` | throttle command · ignition retardation from MBT | % · °CA |
| `u_l` · `P_l` | load on/off · modeled load power | 0/1 · W |
| `U_Bat`, `I_Gen`, `lambda`, `cont_out` | not needed for identification | |

> [!WARNING]
> `du_ign` is exactly 0 in **all five files**. No data validates the ignition-to-torque path (`k_ζ`), so the second controller input rests on the manual's formula only.

---

## 5. The plant model

Causality chain (manual Fig. 2.5, p. 17):

```text
u_alpha → Throttle Area → Throttle Air Mass Flow → Intake Manifold → Engine Air Mass Flow ┐
                                  ↑ p_m, θ_a, p_a            ↑ θ_m       p_m, p_e, ω_e ↓
                 Δu_ζ → Engine Torque Generation → Engine Inertia → ω_e      (Load Torque: P_l, u_l)
```

| Quantity | Description |
|----------|-------------|
| Inputs | `u_α` throttle 0…100 %; `Δu_ζ` ignition retardation from MBT in °CA, **≤ 0** (positive values are replaced by 0 on the bench) |
| States / output | `ω_e`, `p_m` (plus two delays) / `ω_e` |
| Disturbance | `u_l`, `P_l` (≈ 1 kW water boiler, ≈ 1.4 kW mechanical); simulation only, never in the controller or the linear model |
| Range / solver | 70-200 rad/s; fixed-step `ode1`, 1 ms; exactly **two** variable transport delays |

**Equations** (manual p. 18-23)

$$A_\alpha=\alpha_0+\alpha_1u_\alpha,\qquad
\dot m_\alpha=\begin{cases}A_\alpha\dfrac{p_a}{\sqrt{R\vartheta_a}}\dfrac{1}{\sqrt2}, & p_m/p_a<\tfrac12\\[2mm]
A_\alpha\dfrac{p_a}{\sqrt{R\vartheta_a}}\sqrt{2\dfrac{p_m}{p_a}\Big(1-\dfrac{p_m}{p_a}\Big)}, & p_m/p_a\ge\tfrac12\end{cases}$$

$$\dot p_m=\frac{R\vartheta_m}{V_m}\big(\dot m_\alpha-\dot m_\beta\big)\quad\text{(isothermal, no }\kappa\text{)}$$

$$\dot m_e=\frac12\frac{p_m}{R\vartheta_m}\lambda_l V_d\frac{\omega_e}{2\pi},\quad
\dot m_\beta=\frac{\dot m_e}{1+\frac{1}{\lambda\sigma_0}},\quad
\lambda_l=\lambda_{lp}\lambda_{l\omega},\quad
\lambda_{lp}=\frac{V_c+V_d}{V_d}-\frac{V_c}{V_d}\Big(\frac{p_e}{p_m}\Big)^{1/\kappa},\quad
\lambda_{l\omega}=\gamma_0+\gamma_1\omega_e$$

$$T_e=\big(e\,p_{m\varphi}-p_{me0f}-p_{me0g}\big)\frac{V_d}{4\pi},\qquad
e\,p_{m\varphi}=(\eta_0+\eta_1\omega_e)\,e_\zeta\,\frac{H_l}{V_d}\,\frac{4\pi}{\lambda\sigma_0}\,\frac{\dot m_\beta(t-\tau_{IPS})}{\omega_e(t-\tau_{IPS})}$$

$$e_\zeta=1-k_\zeta\,\Delta u_\zeta(t-\tau_{seg}/2)^2,\quad
\tau_{IPS}=\frac{2\pi}{\omega_e},\quad \tau_{seg}=\frac{4\pi}{5\omega_e},\quad
p_{me0f}=\frac{4\pi\beta_0}{V_d},\quad p_{me0g}=p_e-p_m$$

$$\dot\omega_e=\frac{T_e-T_l}{\Theta_e},\qquad T_l=\frac{P_l}{\omega_e\,\eta_{gen}}$$

**Parameters**

| Parameter | Unit | Value / initial guess | Identified (bench fit) |
|-----------|------|----------------------:|-----------------------:|
| `α₀` | m² | 3e-6 | 1.776e-6 |
| `α₁` | m²/% | 6e-6 | 5.801e-6 |
| `V_m` | m³ | 7e-3 | 7.5e-3 (hardly moved) |
| `γ₀` | – | 0.6 | 0.5371 |
| `γ₁` | s/rad | 0.002 | 0.0018 |
| `η₀` | – | 0.3 | 0.4282 |
| `η₁` | s/rad | −3e-4 | −5.096e-4 |
| `β₀` | Nm | 7 | 11.13 |
| `Θ_e` | kg m² | 0.2 | 0.1848 |

Known constants: `R = 287` J/(kg K), `V_d = 2.48e-3` m³, `V_c = 2.48e-4` m³, `κ = 1.35`, `σ₀ = 14.7` (table; the text says 14.67), `H_l = 42.5e6` J/kg, `k_ζ = 2.3345e-4` 1/(°CA)², `η_gen = 0.7`, `λ = 1`.

**Simulink models in the repo**

| Model | Role |
|-------|------|
| `Engine_Plant.slx` | physical units; replays `T_a, p_a, T_m, p_e, P_l, u_l` from `data.meas`; with `simcfg.omega_meas = 0` it simulates its own speed. MATLAB Function blocks read workspace constants only if declared as **Parameter data** |
| `Engine_Plant_CL.slx` | copy of `Engine_Plant` with an extra outport `omega_e`, to close the loop |
| `Engine_Plant_Norm.slx` | normalized (Fig. 2.11), delays as 4th-order Padé State-Space blocks (frozen at the linearization speed), 10 states, no load. Needs `ident, omega_e_nom, u_alpha_nom, delta_u_nom, Q_nom, p_m_nom, theta_a_nom, p_a_nom, theta_m_nom, p_e_nom, A1..D1, x0_1, A2..D2, x0_2` (set by `LinNom_bench.m`) |
| `Engine_Plant_SteadyState.slx` | finds the steady state for a given `u_alpha_nom` (used by `fzero`) |

---

## 6. Procedure per milestone

<details open>
<summary><b>Milestone 2: identification (manual p. 25-30)</b></summary>

Modular, linear least squares whenever possible:

1. **`α₀, α₁`** (linear LS, quasistatic data): `A_α = ṁ_α·√(2Rϑ_a)/p_a` against `u_α`; requires `p_m/p_a ≤ 0.5`.
2. **`γ₀, γ₁`** (linear LS, quasistatic data): `λ_lω = (4πR/V_d)·ϑ_m ṁ_α/(p_m ω_e λ_lp)·(1+1/(λσ₀))`.
3. **`V_m`**: `fminsearch` on `Σ(p_m − p̂_m)²`, throttle flow from the model, measured `ω_e` fed in.
4. **`η₀, η₁, β₀, Θ_e`**: nonlinear fit (`fminsearch` / `fmincon` with bounds, e.g. `Θ_e > 0`), `ω_e` saturated to 20-500 rad/s. `η₀` partly compensates for `β₀`, so values need not be physical.
5. **Validate** on data not used for the fit.

Class hints: use the simulated `p_m` (feedback) in the identification, not the measured one, otherwise the optimizer diverges · initialize integrators from the data (`p(1)` or `mean(p(1:10))`) · fixed step sizes only ·
with the course data, fit on `dynamic_0003` and validate on `dynamic_0002` (the other way round failed in earlier years) · normalize data before least squares (`cond(MᵀM) = cond(M)²`) · sensible start values (`V_m` ≈ 3 × `V_d`).
</details>

<details open>
<summary><b>Milestone 3: normalization and linearization (p. 31-32)</b></summary>

1. Pick nominal inputs and run to steady state (states, outputs, delay times).
2. Keep only two delay blocks; replace each by a **4th-order Padé** (`pade`, State-Space block, initial state `x₀ = −A\B`); normalize input and output of each Padé element but **not** its states.
3. Build the normalized model: every input, state and output divided by its nominal value (Fig. 2.11).
4. `linmod(model, x0, [1;1])` on the **normalized** model. Expect 10 states, 2 inputs, 1 output, D = 0; check the step response and `cond`.

Class hints: normalize first, linearize afterwards · the linearization point must be a true equilibrium · all matrix entries should be around 1 · to compare with the nonlinear model, denormalize and add the nominal point back (Fig. 1.3).
</details>

<details open>
<summary><b>Controller specifications (p. 32-33)</b></summary>

| Requirement | Value |
|-------------|-------|
| Reference speed | 70-200 rad/s |
| Disturbance | load switched randomly |
| Steady-state error (constant load, reference step) | zero |
| Minimum speed | ≥ 50 rad/s (stall) |
| Overshoot after a load step | reasonable |
| Minimum return difference | μ = min \|1 + L(jω)\| ≥ 0.5 |
| Crossover of L = P·C | preferably ≤ 4 rad/s (noisy signals) |
| Sampling | T_s = 1 ms, with T_s < π / (5 ω_c) |
</details>

<details open>
<summary><b>LQGI design (p. 33-36)</b></summary>

- **Extension** (integrator on the throttle channel): `Ae = 0`, `Be = [1 0]`, `Ce = [K₁; 0]`, `De = I`.
- **Extended plant:** `A = [As, Bs·Ce; 0, Ae]`, `B = [Bs·De; Be]`, `C = [Cs, Ds·Ce]`.
- **Gains:** `K = lqr(A, B, CᵀC, diag(r₁, r₂))`, `L = lqr(Aᵀ, Cᵀ, B·Bᵀ, q)ᵀ` (small `q` = fast observer, trust the measurement).
- **Controller** (`Dc = 0`, input `e = ω_ref − ω`):

  `ISCS_Ac = [Ae, −Be·K; 0, A−B·K−L·C]` · `ISCS_Bc = [Be·Dc; −L]` · `ISCS_Cc = [Ce, −De·K]` · `ISCS_Dc = De·Dc`

- **Discretize** with Tustin (`c2d`) at 1 ms. Guideline: observer poles about 3× faster than those of `A−BK`. Test with band-limited white noise.
- The ignition should return to its nominal value after the throttle has adapted (Fig. 2.3).
</details>

<details open>
<summary><b>Milestone 4: competition (p. 39)</b></summary>

Files `controller1.mat` (and `controller2.mat`) containing:

| Variable | Size / value |
|----------|--------------|
| `ISCS_Ad`, `ISCS_Bd`, `ISCS_Cd`, `ISCS_Dd` | 12×12, 12×1, 2×12, 2×1 |
| `ISCS_Tu` | `diag(u_α,nom, Δu_ζ,nom)` |
| `ISCS_Ty` | `ω_e,nom` |

$$J=\int\Big(0.2\,k_{max}^{2.5}\,\lvert\omega_e-\omega_{e,ref}\rvert+\Big\lvert\frac{du_\alpha}{dt}\Big\rvert\Big)dt,\qquad k_{max}=\frac{1}{1-k_\zeta\,\Delta u_{\zeta,nom}^2}$$

`u_α` in %, limited to 0…100. A large `|Δu_ζ,nom|` costs fuel (`k_max`) but gives the ignition more authority: a design trade-off.
</details>

---

## 7. Results so far

### Identification and model quality
Simulated against measured speed and manifold pressure (RMSE):

| Fit / data | ω_e | p_m |
|------------|----:|----:|
| `ident_fit.mat` on `studentId_0002` (fit data) | 3.51 rad/s | 1262 Pa |
| `ident_fit.mat` on `studentId_0003` | 8.10 rad/s | 1640 Pa |
| bench fit, `studentId_0003` first 60 s (fit) | 9.7 rad/s | 987 Pa |
| bench fit, `studentId_0003` last 60 s (validation) | 9.6 rad/s | 2063 Pa |

Shape and timing of `ω_e` and `p_m` agree. The error is a **speed-dependent offset** (simulated minus measured speed):

| Measured speed | 77 | 133 | 171 | 201 | 242 rad/s |
|----------------|---:|----:|----:|----:|----------:|
| Offset | +4.0 | +3.3 | −2.6 | −7.5 | −15 rad/s |

Above 200 rad/s the γ fit is an extrapolation. At 1 % throttle the simulated `p_m` is about 2200 Pa too low. The model oscillates at low speed where the data does not. The load is not the main error source.

### Linearization (`LinModel_bench.mat`, `LinModels_bench.mat`)
- Nominal point: ω_e = 140 rad/s, Δu_ζ,nom = −7 °CA, u_α,nom = 2.367 %, p_m = 19785 Pa. System 10×10, **stable** (largest real part −1.24, slowest pair −1.24 ± 1.48j); it behaves like a second-order system (Hankel values), the Padé states are fast.
- `cond(A) = 1.55e19` (Padé companion form), 1.9e4 after `balance`. **Always balance before designing.**
- Normalized DC gain: **0.73** from `u_α`, **−0.017** from `Δu_ζ`. At −7 °CA the ignition has almost no authority (more at −15 °CA, at higher `k_max` cost).

| Speed [rad/s] | 70 | 100 | 140 | 200 |
|---------------|---:|----:|----:|----:|
| Largest real part of A (Δu_ζ,nom = −7) | −0.36 | −0.72 | −1.24 | −2.14 |
| u_α,nom [%] (Δu_ζ,nom = −7) | 0.904 | 1.493 | 2.367 | 3.887 |

Stable at all 8 sweep points; the 70 rad/s points had not settled after 30 s (drift ≈ 1.2 rad/s).

### Why the first controller stalled (2026-11-16)
The first LQGI design (linear model at 140 rad/s without load, `r₁ = 10`, `r₂ = 10`, `q_w = 100`, `q_obs = 1e-6`; min |1+L| = 0.864, crossover 3.03 rad/s) stalled for references ≤ 90 rad/s with load. Cause:

- The load is a **constant-power load**, `T_l = P_l/(ω_e η_gen)`: its torque rises when the speed falls. Linearized, it adds `+P_l/(ω_e² η_gen Θ_e)` to the speed equation, which the load-free linear model does not contain.

| Speed [rad/s] | 70 | 100 | 140 | 200 |
|---------------|---:|----:|----:|----:|
| Slowest plant pole, load off [1/s] | −0.36 | −0.72 | −1.24 | −2.14 |
| Slowest plant pole, 1.2 kW load on [1/s] | **+0.55** | −0.27 | −1.01 | −1.33 |
| First controller, load on: closed loop / min \|1+L\| | **unstable** / 0.16 | stable / 0.52 | stable / 0.85 | stable / 0.90 |

- **Physical limit of the model:** a 1.2 kW step at 70 rad/s is ≈ 24 Nm on 0.185 kg m², about −130 rad/s². Even an ideal reaction (throttle to 100 % and ignition to MBT at the instant of load-on) only keeps 61.8 rad/s; with a 50 ms reaction delay 50.8 rad/s; a 20 % throttle step with 50 ms delay stalls. At 100 rad/s a 5 % throttle step is enough (minimum 76 rad/s). **No feedback controller can survive a 1.2 kW load step at 70 rad/s in this model.**
- The recordings contain no load-on event below 129 rad/s (at fixed throttle the real engine dipped by 60-85 rad/s from 130-150 rad/s and kept running), so the loaded low-speed range is **not validated by data**.

### LQGI design (`William/LQGI_run_William.m`)
The design model is now a low-speed operating point of `LinModels_bench.mat` **with the linearized load switched on**, and every design is checked on all 8 cases (70/100/140/200 rad/s, load off and on).
Several hundred designs (design point, load, weights, observer speed) were scanned on these linear criteria; 238 that met them were tested with load steps on the nonlinear plant, a shortlist with recorded noise; two were kept:

| | Controller 1 (`ctrl = 1`) | Controller 2 (`ctrl = 2`) |
|---|---|---|
| Design point | 100 rad/s, `Δu_ζ,nom = −15`, 1.8 kW load | 70 rad/s, `Δu_ζ,nom = −15`, 1.8 kW load |
| Weights `r₁ / r₂ / q_w / q_obs` | 3 / 1 / 100 / 1e-6 | 10 / 10 / 100 / 1e-6 |
| `ISCS_Tu`, `ISCS_Ty` | diag(1.562 %, −15 °CA), 100 rad/s | diag(0.951 %, −15 °CA), 70 rad/s |
| Stable in all 8 cases | yes | yes |
| Worst min \|1+L\| (need ≥ 0.5) | 0.504 (70 rad/s, load on) | 0.703 |
| Crossover | 4.8-5.8 rad/s | 5.0-6.1 rad/s |
| Character | lowest cost in the tests, uses the ignition strongly | larger margin, uses the ignition less |

Notes: the crossover is **above the 4 rad/s hint** of the manual (p. 33); the hint is about noise, and the designs were tested with recorded noise instead. `Δu_ζ,nom = −15` costs `k_max^2.5 = 1.144` in *J* (1.029 at −7) but gives the ignition authority.
The "observer 3× faster" guideline is not reachable (limited by the plant's slow pole). *Inferred:* the controller works on normalized deviations from the nominal point (Fig. 2.15, p. 39); the manual does not state this.

### Closed loop on the nonlinear plant (`M3 Controller/_Testing/test_controller.m`, `models/Bench_ISCS.slx`)
The table below was produced with the first personal bench; `test_controller` reproduces it (same J = 680 for controller 1, seed 1).
Bench: discrete controller from the `.mat` file → one sample delay → `ISCS_Tu` → limits (throttle 0-100 %, ignition −30…0 °CA) → `Engine_Plant_CL.slx`; constant ambient conditions; 1.2 kW load switched by the script;
measurement noise = the speed recorded on the bench (`studentId_0002`) minus its 0.2 s moving average (std 0.21 rad/s, 7 % of its power above 50 Hz). Cost *J* evaluated from 15 s to 119 s.

| Test (104 s evaluated) | Controller 1 | Controller 2 |
|------|-------------:|-------------:|
| Random references 90-200 rad/s + random load, seed 1 / 2 / 3: *J* | 680 / 777 / 786 | 796 / 913 / 915 |
| … minimum speed [rad/s] | 60.7 / 68.1 / 59.3 | 61.3 / 67.3 / 62.5 |
| Constant 90 rad/s, five load steps: *J*, speed range | 583, 60.8-104.3 | 660, 60.4-106.1 |
| Constant 140 rad/s, five load steps: *J*, speed range | 554, 127.7-149.2 | 642, 126.1-152.8 |
| Constant 200 rad/s, five load steps: *J*, speed range | 552, 191.6-207.5 | 640, 187.2-211.8 |
| Stall (< 50 rad/s) | none | none |

- For comparison, the first controller in the same kind of random test: *J* = 753 / 728 / 1207 with the speed below 50 rad/s in all three runs, and a stall at a load step at 90 rad/s.
- **About 85-90 % of *J* is throttle activity** (e.g. 619 of 680), mostly caused by measurement noise. A faster observer survives lower speeds but raises this term; a slower one lowers it but stalls at load steps below 100 rad/s. The recorded noise is used instead of white noise because it is mostly low-frequency.
- **Limits that remain:** a load step at a reference of 80 rad/s stalls both controllers (scan without noise); at 70 rad/s it cannot be survived at all. The ignition lower limit of −30 °CA is an **assumption** (the manual gives none); both controllers were also run with −20 °CA without a stall.
  The ignition-to-torque path is not validated by data (`du_ign = 0` in all recordings), and both controllers rely on it.

### Test bench set (2026-11-29, `M3 Controller/TestBench_3011/`)
The tables of the two sections above are the state of 2026-11-16 (William's first two controllers). All values here are **simulation**.

| File | Made by | `Δu_ζ,nom` | *J* standard ¹ | *J* `robust_test` | stalls in its 11 stress cases | Main weak spot found |
|---|---|---:|---:|---:|:--:|---|
| `controller1` | new design | −27 | 680 | 866 | 0 | throttle lag together with V_m ×1.5 |
| `controller2` | new design | −27.75 | 762 | 979 | 0 | same; down-step with load (narrow) |
| `controller3` | Jeremie (copy) | −30 | 459 | 534 | 0 | large down-steps; ignition without effect |
| `controller4` | William (copy of his controller 2) | −15 | 899 | 1160 | 2 | throttle lag, V_m ×1.5 |
| `controller5` | Leon (copy of `Leon/controller1.mat`) | −15 | 436 ² | 528 | 4 | μ = 0.40 at 70 rad/s with load (< 0.5) |
| `controller6` | new design (spare) | −29.25 | 523 | 632 | 0 | large down-steps |
| `controller7` | variant of `controller4` (`qobs` 1e-5 instead of 1e-6) | −15 | 712 | 885 | 2 | as 4; worse with 1.4 kW load |

¹ mean of `test_controller` seeds 1-5 (ignition limit −30). ² seeds 1-3 re-run, seeds 4-5 from Leon's optimizer log.
Compare *J* only within one column. The session plan (run order, questions for the TA) is no longer kept in the repository; what was actually run is in the next section.

**How controllers 1, 2 and 6 were designed.** Same LQGI as the manual (p. 33-36). The design model is the equilibrium linearization of `linplant.m`
plus the linearized constant-power load in the speed equation. A computer search over design speed, `Δu_ζ,nom`, design load, `r₁`, `r₂`, `q_w`, `q_obs`
scored designs on the nonlinear plant (cost *J* and stall limits under perturbed parameters), using a vectorized MATLAB copy of the bench that matched
Simulink's *J* within 0.1 % on three controllers. The costs were then checked on random profiles not used in the search and in the Simulink bench.
The stress cases were search targets, so passing them is **not independent evidence**. The search scripts are **not in the repository**;
`build_testbench_set.m` only rebuilds the files from the chosen parameters (`controller5` and `controller7` are not rebuilt by it).

**What was learned (simulation)**
- **Large down-steps without load** (200 → 70, ignition limit −40, lowest speed): files 1: 62, 2: 57, 3: **33**, 4: 70, 5: **37**, 6: **38**, 7: 70. With ramps of 100 rad/s per second or slower, files 1-4 and 6 stay at 69 rad/s or higher.
- **Load steps:** the lowest reference that survives one is 82-90 rad/s at 1.2 kW and 86-94 rad/s at 1.4 kW (files 1-4, 6 and 7; file 5 was not tested for this).
- **Load power:** the median recorded load is 1.10-1.16 kW (peaks about 1.39 kW). With 1.4 kW several files drop below 50 rad/s on some random profiles (simulation).
- **Ignition limit:** between `Δu_ζ,nom` and −40 °CA, *J* of files 1-4 and 6 changes by less than 1 %. **Without any lower limit** they request −160 to −396 °CA for short phases, where the model is not valid.
- **Crossover:** all files cross over above the manual's hint of 4 rad/s (5.6-8.7 rad/s). In a random search of 2500 designs, 15 met crossover ≤ 4 and μ ≥ 0.5; all of them stalled in at least 16 of 18 stress cases in simulation.
- **Tuning for *J*:** most of *J* is throttle movement; the noise-weighted gain from speed noise to throttle predicts it well. Making only the observer of `controller4` slower (`controller7`) lowers *J* by about 21-24 %, at the price of lower margins against a heavier load and throttle lag.
- A search that put robustness first found nothing more robust than `controller2`.

### Test bench session 2026-11-30 (`M3 Controller/TestBench_3011/results3011/`)
Five runs on the bench, recordings `ctrltest_0010` to `ctrltest_0014.mat` (field `meas`, 1 kHz, `du_ign` ≠ 0 for the first time), photos of the bench screens in `TestBench_3011/photos/`.

**Which controller was in which run** is not in any log. It was reconstructed (`results3011/run_info.m`): each recorded `omega_e` and reference were passed through all 25 distinct controller files of the repository and compared with the recorded `du_ign`. The matching controller reproduces it with RMS 0.1-0.6 °CA, the next best is 3 to 50 times worse.

| Run | Controller | `Δu_ζ,nom` [°CA] | ω_nom [rad/s] | Length | Result (from `plots/summary_results3011.csv`) |
|---|:--:|---:|---:|---:|---|
| `ctrltest_0010` | 9 | −15 | 120 | 19 s | constant reference 104.7 rad/s; **stalled** within 3 s of the load switching on at 10 s (speed below 50 rad/s at 13.2 s) |
| `ctrltest_0011` | 2 | −27.75 | 79 | 120 s | full profile, lowest speed 62.7 rad/s, RMSE 10.0 rad/s |
| `ctrltest_0012` | 8 | −30 | 90 | 16 s | constant reference 104.7 rad/s; **stalled** within 2 s of the load switching on at 10 s (speed below 50 rad/s at 11.8 s) |
| `ctrltest_0013` | 12 | −16 | 120 | 120 s | full profile, lowest speed 50.9 rad/s, **slow tracking**, RMSE 18.9 rad/s |
| `ctrltest_0014` | 3 | −30 | 90 | 120 s | full profile, lowest speed 59.2 rad/s, RMSE 10.4 rad/s, **oscillates** |

**Label correction:** `results3011/Controller_Matrixvergleich.txt` and `Leon/controller_8_12_readout.m` (and the team chat) label run 0013 as controller 8 and run 0014 as controller 12. The data say 0013 = controller 12, 0014 = controller 3, and controller 8 belongs to run 0012. Not confirmed by a lab log. Runs 0011, 0013 and 0014 use the same reference profile (83.8-209.4 rad/s) and can be overlaid.

**What the recordings show**
- **Oscillation:** speed, throttle and ignition oscillate together at 1.4-1.85 Hz (9-12 rad/s). The ignition swings about 48-50 °CA peak to peak, nearly its whole −50…0 range, so it probably hits its limits (not checked how long). Measured (spectrum of the recording) in run 014 and run 013 (at 12-20 s with the load on, and at 70-90 s); also visible in run 011 in the overlay plot. The cause is not established; one possibility is that the real ignition-to-torque gain is higher than the model's (the ignition path was never validated before).
- **Slow tracking of controller 12:** total loop crossover 3.9 rad/s and throttle K_I of only 0.0025, see the table below.
- **Cost *J* of the recordings was not computed:** the recorded `u_alpha` is the measured throttle with sensor noise, so the integral of |du_α/dt| is dominated by noise (about 14000 for run 0011 against about 760 in simulation).

**Controller numbers** (computed from the matrices with a Python port of `linplant.m` and `freq_analysis.m`; `wc` and `KI` reproduce `Overview/overview_table.csv` for controllers 1-4; recompute in MATLAB with `_Testing/rename_controllers.m`):

| Controllers | total loop crossover `wc` [rad/s] | throttle `KI` [% per (rad/s) per s] | `Δu_ζ,nom` [°CA] | nominal speed [rad/s] |
|---|---:|---:|---:|---:|
| 1, 2, 4, 6, 7 (first set) | 6.8-8.7 | 0.021-0.081 | −27 to −29 (4 and 7: −15) | 70-87 |
| 9-13 (`Low_crossover_frequency`) | 3.9-4.0 | 0.0014-0.0025 | −15 to −18 | 118-120 |
| 14, 15 (`Separated_throttle_ignition`) | 3.7-3.8 | 0.004-0.007 | −27, −28 | 74-81 |
| 16-18 | 3.4-3.5 | 0.004-0.008 | −30 | 103-112 |
| 3 (run 014), from `overview_table.csv` | 9.36 | 0.034 | −30 | 90 |

Definitions: `wc` = highest gain crossover of L = P·C over 70/100/140/200 rad/s and load 0 / 1200 W; `KI` = |C_throttle(jω)|·ω for ω → 0 in physical units. The throttle K_I of controllers 9-13 is 10 to 40 times lower than that of the first set (inferred explanation of the slow run 013). The oscillation of runs 011 and 014 (9-11 rad/s) lies close to or above the total crossover of those controllers (7.87 and 9.36 rad/s); inferred from two runs.

**Files**
- `William/controllers/Controllers_3011/`: copies of William's bench controllers (1, 2, 4, 6, 7, 9-18) named `c12_du16_w120_th1121_ig1043_wc3p9_KI0p0025.mat` (controller 12 with: `du` nominal ignition retard −16 °CA, `w` nominal speed 120 rad/s (`ISCS_Ty`), `th` throttle frequency 1121 rad/s and `ig` ignition frequency 1043 rad/s (controller alone, highest frequency with gain 1, normalized error → command), `wc` total loop crossover 3.9 rad/s, `KI` throttle integral gain 0.0025; decimal point written as `p`). The originals stay in `TestBench_3011/` because `overview_controllers.m`, `build_testbench_set.m` and `run_info.m` use those paths. `_Testing/rename_controllers.m` (shared, for any folder of controller files: a dialog asks for the folder, or set `folder` at the top) computes the numbers in MATLAB, writes `controller_overview.csv` into that folder and, with `doRename = true`, renames the files (default `false` = only look; needs `freq_analysis.m`). Controllers of teammates were not copied.
- `results3011/plot_results3011.m`: one figure per run (speed, throttle, ignition, load) and `plots/summary_results3011.csv`. `plot_compare_full_runs.m`: runs 0011, 0013, 0014 overlaid. `plot_testbench_session.m`: speed against reference only. `run_info.m`: run-to-controller table.
- `results3011/Controller_Matrixvergleich.*` carry the wrong run labels described above.

### Why the bench oscillated, and the model fixes (2026-12-06)
On the bench every controller oscillated at about 0.11 × engine speed (≈ 9.5 rad/s at 84 rad/s, 11-12 at 105, 16 at 157), much more than predicted. Two causes, both checked against the recordings (Python analysis; the MATLAB scripts below are not yet run):

1. **Speed sensor missing in the design tools.** The ECU gets one speed value per crank revolution (mean of the last revolution, held). The recordings confirm it: the speed updates every 0.95-1.0 revolutions. `Bench_ISCS.slx` has had the block since 2026-11-30 17:12 (after the session), but `linplant.m`, `freq_analysis.m` and the fast bench did not. **Fixed:** `linplant.m` now also returns `L.sens` and `L.sysSens` (plant + sensor; `L.sys` is unchanged because the 12-state design needs it), `freq_analysis.m` includes the sensor and the bench's 1-sample delay (option `sensor`, default `true`; `false` gives the old numbers), `Overview/lib/fastbench.m` simulates the sensor. `_Testing/add_speed_sensor.m` adds the block to `Bench_Live.slx` and `Observer_Test_Live.slx` (run once in MATLAB).
2. **Engine inertia and manifold volume too large.** Fed with the recorded throttle and ignition, the model moved the speed about 3× too little (`results3011/plots/bench_vs_model.png`, `model_gain_mismatch.png`). Load switches without controller give **Θ_e ≈ 0.117 kg m²** (was 0.185; median of 21 switches, range 0.06-0.20); the measured manifold pressure gives **V_m ≈ 5.8e-3 m³** (was 7.5e-3, the value that "did not move" in the first identification). Both change only the dynamics, not the steady state. Speed fit on the bench segments: R² 0.55 → 0.80. **Fixed by** `M2 Identification/ParID_bench3011.m`: it recomputes both, saves `ident_fit_bench.mat` (old one kept as `ident_fit_bench_before3011.mat`) and reruns `LinNom_bench` and `LinSweep_bench`, so every tool that loads these files uses the new values.

With both fixes the model predicts the bench: controllers 2, 3 and 8 have a gain margin of 0.95-1.4 (μ 0.03-0.18) at 84-105 rad/s, i.e. at the stability limit, and the oscillation frequency within about 1 rad/s; controllers 9 and 12 have μ ≈ 0.55 (small oscillation, as measured). Before, the model gave gain margins of 13-56. **All controllers designed before 2026-12-06 were designed on the old model and must be re-checked with `freq_analysis` after running `ParID_bench3011.m`.** Remaining gap: the bench still moves 1.0-1.5× (controllers 2, 3, 8) to about 1.9× (9, 12) more than the new model; λ swings by ±10 % on the bench at the oscillation frequency while the model assumes λ = 1.

### Preliminary exercise (intake manifold, not in this repo)
Done: `V_m = 0.00923 m³`, `λ_lω = 1.0379`, eigenvalues of A −2.474 and −4.093 1/s, validation RMSE ≈ 850 Pa. Its scripts (`Main`, `Parameters`, `ParID`, `Modelerror`, `Linearization`, `ParIdDemo/` with `fminsearch`) are the template for M2 and M3.

---

## 8. Open items

- [x] Shared closed-loop bench with load, recorded noise and cost *J*: `M3 Controller/_Testing/test_controller.m` + `models/Bench_ISCS.slx` (any controller file, several files in one table).
- [x] Team members designed controllers: William (2), Jeremie (1), Leon (1); candidates collected in `TestBench_3011/`.
- [x] `robust_test` comparison and frequency analysis of the candidates (see section 7; `controller5` is not in the saved frequency figures).
- [x] Frequency analysis scripts (`freq_analysis.m`, `run_freq.m`) and their check against the nonlinear model.
- [x] Controller convention confirmed by class 9, slide 12: `u = ISCS_Tu·(C·x + D·e + 1)`, `e = ω_ref − ω`, throttle first, `Δu_ζ ≤ 0` clamp, no anti-windup shown.
- [x] **Bench session Nov 30** done (5 runs, recordings in `TestBench_3011/results3011/`, see section 7).
- [ ] Open from the session: the TA's answers are not written down in the repo. Still unknown: the **lower limit of `Δu_ζ`** on the ECU (class 9 slide 4 gives −40…−10 for the *nominal* value, slide 8 writes the range as `Δu_ζ,nom … 0`), whether there is stall protection, and whether the file names `controller1.mat` … work as they are.
- [ ] After the session: compute *J* from the recordings (needs a filtered or commanded throttle, the measured `u_alpha` is too noisy), compare the ranking with the simulation, compare the speed noise, and use the first data with `du_ign ≠ 0` to check the ignition path (is its gain higher than the model's, which would explain the oscillation?). Then choose the two controllers to submit.
- [ ] Correct the run labels in `results3011/Controller_Matrixvergleich.*`, `Leon/controller_8_12_readout.m` and the team's notes (013 = controller 12, 014 = controller 3), and confirm them with the lab log if there is one.
- [ ] Run `M2 Identification/ParID_bench3011.m` and `_Testing/add_speed_sensor.m` once in MATLAB, commit the new `.mat` / `.slx` files, then re-check all candidates with `freq_analysis` (μ ≥ 0.5 with the sensor) and redesign where needed.
- [ ] Run `_Testing/rename_controllers.m` once in MATLAB and compare its `wc` / `KI` with the numbers above.
- [ ] Decide whether `controller7` replaces `controller4` in the run set.
- [ ] Load steps at references below about 85-90 rad/s still stall the model; check how the real engine behaves there (no recording has a load step below 129 rad/s).
- [ ] Large sudden down-steps of the reference: possible improvement by anti-windup is not available in the competition format (linear 12-state controller).
- [ ] Observer-error graph: only `_Template/LQGI_run_Template.m` and the scripts that copy its last lines save `<name>_observer.mat`; the files in `TestBench_3011/` have none.
- [ ] Reduce the identification error (fit restricted to 70-200 rad/s; `V_m` did not move from its guess).
- [ ] Ask the supervisors for a recording with ignition steps, or accept the manual's formula for `Δu_ζ`.
- [ ] Manual p. 23 bonus question: which part accounts for the auxiliary power (probably `β₀`/`η₀`, unconfirmed). Manual p. 31 bonus question: why are the Padé states not normalized.
- [ ] `resources/project/` shows staged deletions in `git status`; `IdleController.prj` is an empty MATLAB project.

---

## 9. Reference

<details>
<summary><b>Course facts</b> (class fact sheet, exercise classes 1-6)</summary>

- **Textbook:** Guzzella / Onder, *Introduction to Modeling and Control of Internal Combustion Engine Systems*, 2nd ed. 2010, with corrigendum. Documents are on Moodle and on the IDSC course page. Lecture Mon 8:15, exercise class Mon 12:15 (ML F 36). A recap on modeling and control was held on Oct 7.
- **Exercises:** theory sheets 1-6 are solved **individually** (solutions on Moodle). The ISCS exercise is group work (at least 3 people; at least 2 who know MATLAB/Simulink and 2 who know control systems).
- **Exam:** oral, 30 min, English or Swiss German. Scope: theory sheets, engine components and operating principles, modeling equations and their assumptions (reproduce or derive them), main engine control tasks, back-of-envelope numbers (atmospheric pressure, lower heating value, fuel properties). **The ISCS exercise is relevant for the exam.**
- **Competition:** the load disturbance is unknown in advance, so the controller must be robust and not tuned to a known profile.
</details>

<details>
<summary><b>Modeling method and Willans model</b> (class 1 and class 5)</summary>

**Model types:** black box (experiments only), white box (physics, known parameters), gray box (physics plus identified parameters; used here).

**Reservoir approach:**
1. Define boundaries, inputs, outputs.
2. Choose reservoirs and level variables (kinetic energy → speed, mass/thermal → pressure, temperature). Fast dynamics → algebraic, relevant → differential equation, slow → constant.
3. Draw the causality diagram (same structure as the Simulink model).
4. Conservation laws: d/dt content = Σ inflows − Σ outflows.
5. Algebraic flow equations as functions of the level variables.
6. Identify parameters (static: least squares, e.g. `λ`; dynamic: `fminsearch`, e.g. `V_m`, `Θ`).
7. Validate with other experiments.

**Willans approximation:** `p_me = e·p_mφ − p_me0`, with `e` the thermodynamic conversion efficiency and `p_me0` friction plus gas-exchange losses; affine in the fuel energy per cycle. Typical values: `e ≈ 0.5` at full load; `p_me0 ≈ 1 bar` for a gasoline engine at idle (closed throttle, pumping losses), `≈ 0.1 bar` at full load. Zero torque while injecting fuel is idling (only losses are covered); efficiency rises with load.
Here: constant friction `β₀`, and `e = η₀ + η₁ω_e` times the ignition efficiency `e_ζ`.
</details>

<details>
<summary><b>Simulink and MATLAB practices</b> (classes 2 and 4)</summary>

- Fixed-step solver with an explicit step, defined once in the parameter file: `simset('SrcWorkspace','current','Solver','ode1','FixedStep',1e-3)`. The intake manifold exercise used 0.01 s, the ISCS uses 1 ms. No variable step in identification.
- Use `Subsystem` blocks (never a separate `.slx` inside the model), `From/Goto`, `Mux/Demux`, `Fcn` for one-line formulas, `MATLAB Function` for algebraic blocks with several inputs (declare the sizes). Keep identification models as copies in which subsystems are deleted.
- No hard-coded values in blocks; define parameters and initial conditions in the parameter file or structs. Integrator initial conditions from data.
- Measurements are "struct with time" and go into `From Workspace` blocks. Add a `Saturation` of 20-500 rad/s on `ω_e` while fitting, otherwise `fminsearch` crashes the simulation.
- The three common linearization mistakes: wrong `linmod` target (not the normalized model), wrong linearization point, states not normalized.
- Do not define the same variable in two parameter files (the last definition silently wins).
</details>

<details>
<summary><b>Control theory quick reference</b> (manual Appendix A and B)</summary>

- **Normalization** `x = z/z₀`; **linearization** `d(δx)/dt = A δx + B δu`, `δy = C δx + D δu` around an equilibrium. With `u₀ ≠ 0`: `δu = (u − u₀)/u₀`, `δy = (y − y₀)/y₀`.
- **Loop gain** `L = P·C`. **Sensitivity** `S = 1/(1+L)` (low at low frequency: disturbance rejection). **Complementary sensitivity** `T = L/(1+L)` (low-pass: noise). **Crossover** `ω_c` (|L| = 1), `t₉₀ ≈ 1.7/ω_c`.
  **Phase margin**: negative means unstable; overshoot rule of thumb `≈ (71° − PM)/117°`. **Minimum return difference** `μ = min|1+L(jω)| = 1/max|S|` (distance to −1; an LQR alone has `μ ≥ 1` and PM ≥ 60°, the observer reduces it).
  An integrating loop gives zero steady-state error. Controllable: `rank[B AB … Aⁿ⁻¹B] = n`; observable: `rank[C; CA; …] = n`.
- **LQR:** `J = ∫(xᵀQx + uᵀRu)dt`, `K = R⁻¹BᵀP` (`lqr(A,B,Q,R)`), `A−BK` is Hurwitz. `R = diag(r₁, r₂)`: small `r` = strong control. `Q = CᵀC` penalizes the output. **Observer** by the dual Riccati equation `L = lqr(Aᵀ,Cᵀ,B·Bᵀ,q)ᵀ`; needs (A,B) controllable and (A,C) observable. Options: observer poles 3× faster than `A−BK`, or check the disturbance step response.
- **Least squares** `M x = y + r`, `x = (MᵀM)⁻¹Mᵀy` (`M\y`). Condition number `κ(A) = ‖A‖·‖A⁻¹‖` amplifies errors in `b` by up to `κ`; `κ(MᵀM) = κ(M)²`, so normalize data first.
- **Useful commands:** `ss, tf, margin, bode, nyquist, lqr, c2d, ssdata, linmod, pade, fminsearch, fmincon`.
</details>
