# Best candidates = the two files handed in for the competition (11.12.2026, group B)
- `controller1.mat`: new LQGI design (du_nom -27.7, nominal 100 rad/s), tuned on the calibrated model + noise, never run on the bench. Official J **279.6**.
- `controller2.mat`: controller D (c21, du_nom -35, nominal 105 rad/s), bench run 0073 on 07.12 (J 295). Official J **275.8**.
Byte-identical to `../William/submit/`. Analysis and lessons: `../William/README.md`, section 0.
Live test: `../William/run_live_bench.m`.
