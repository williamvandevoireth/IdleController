LinModels_bench_jeremie.mat = M3 Controller/LinModels_bench.mat as it was in commit 0326457 (06.12, before William's
ParID_bench3011 overwrote it): identified parameters with Theta_e = 0.1848 kg m^2 and Vm = 7.51e-3 m^3. All tools of this
folder (replay_bench, lin_cal, check_controller, design_v2, validate_early) load THIS file, so that the calibration factors
(Vm x0.7723 -> 5.8e-3 m^3, k_zeta dynamic x1.6, +1 revolution of ignition delay) are applied to the base they were fitted on.
