%% make_bench_jeremie.m  -  builds Bench_ISCS_Jeremie.slx = Bench_ISCS (William: speed sensor + ECU limits) + extra dynamics
% Inserted blocks (all parameters read from the base workspace; with their defaults the model equals Bench_ISCS):
%   meas_delay  between "speed sensor + noise" and the error sum : DelayLength xd_meas [samples = ms]   (default 0)
%   thr_delay   between the limited throttle command and the plant : DelayLength xd_thr  [ms]           (default 0)
%   thr_lag     first-order lag of the throttle, time constant tau_thr [s] (0 = one extra 1 ms sample only)
%   ign_delay   between the limited ignition command and the plant: VARIABLE delay of xd_ign [ms] + nrev_ign crank
%               revolutions, the length (in samples) recomputed every sample from the engine speed (default 0 + 0)
%   ign_noise   added to the ignition after ign_delay: combustion-to-combustion torque scatter expressed as an equivalent
%               ignition variation [degCA], from the workspace timeseries ign_noise_ts (replay_bench builds it from sigma_ign)
%   ign_hyb     (06.12 evening) hybrid ignition gain, just before the plant: y = lp(u) + ign_dyn*(u - lp(u)), lp = first-order
%               low-pass with time constant ign_tlp [s]; with k_zeta x1 in the plant this gives the static efficiency of the
%               static means of 30.11 and an ignition gain x ign_dyn on fast changes (the oscillations). ign_dyn = 1: no effect.
%               Output limited to [-90, 0] degCA (the efficiency curve of the plant is symmetric about 0).
% Run once (and again only if Bench_ISCS changes). Does not modify Bench_ISCS.
here = fileparts(mfilename('fullpath'));   main0 = fileparts(fileparts(here));
src  = fullfile(main0, 'M4 Competition', 'models', 'Bench_ISCS.slx');
dst  = fullfile(here, 'Bench_ISCS_Jeremie.slx');
mdl  = 'Bench_ISCS_Jeremie';
if bdIsLoaded(mdl), close_system(mdl, 0); end
copyfile(src, dst, 'f');
load_system(dst);

% measurement delay
delete_line(mdl, 'Add1/1', 'Add2/1');
add_block('simulink/Discrete/Delay', [mdl '/meas_delay'], 'DelayLength', 'xd_meas', 'InitialCondition', 'ISCS_Ty', ...
          'SampleTime', 'Ts', 'Position', [520 60 560 100]);
add_line(mdl, 'Add1/1', 'meas_delay/1', 'autorouting', 'on');
add_line(mdl, 'meas_delay/1', 'Add2/1', 'autorouting', 'on');

% throttle: pure delay + first-order lag   x+ = a x + (1-a) u, y = x,  a = exp(-Ts/tau_thr)
delete_line(mdl, 'split/1', 'Plant/1');
add_block('simulink/Discrete/Delay', [mdl '/thr_delay'], 'DelayLength', 'xd_thr', 'InitialCondition', 'ISCS_Tu(1,1)', ...
          'SampleTime', 'Ts', 'Position', [820 200 860 240]);
add_block('simulink/Discrete/Discrete State-Space', [mdl '/thr_lag'], 'A', 'exp(-Ts/max(tau_thr,1e-12))', ...
          'B', '1-exp(-Ts/max(tau_thr,1e-12))', 'C', '1', 'D', '0', 'InitialCondition', 'ISCS_Tu(1,1)', ...
          'SampleTime', 'Ts', 'Position', [900 200 960 240]);
add_line(mdl, 'split/1', 'thr_delay/1', 'autorouting', 'on');
add_line(mdl, 'thr_delay/1', 'thr_lag/1', 'autorouting', 'on');
add_line(mdl, 'thr_lag/1', 'Plant/1', 'autorouting', 'on');

% ignition delay
delete_line(mdl, 'split/2', 'Plant/2');
add_block('simulink/Discrete/Delay', [mdl '/ign_delay'], 'DelayLengthSource', 'Input port', 'DelayLengthUpperLimit', '400', ...
          'InitialCondition', 'ISCS_Tu(2,2)', 'SampleTime', 'Ts', 'Position', [820 280 860 320]);
add_block('simulink/Discontinuities/Saturation', [mdl '/ign_w_sat'], 'UpperLimit', '1e4', 'LowerLimit', '30', ...
          'Position', [660 420 700 450]);
add_block('simulink/User-Defined Functions/Fcn', [mdl '/ign_len'], 'Expression', ...
          'xd_ign + nrev_ign*6.283185307/u/Ts', 'Position', [720 420 800 450]);       % delay length in samples
add_block('simulink/Discontinuities/Saturation', [mdl '/ign_len_sat'], 'UpperLimit', '400', 'LowerLimit', '0', ...
          'Position', [820 420 860 450]);
add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/ign_len_int'], 'OutDataTypeStr', 'uint32', ...
          'RndMeth', 'Round', 'Position', [760 470 800 490]);
add_line(mdl, 'Plant/1', 'ign_w_sat/1', 'autorouting', 'on');
add_line(mdl, 'ign_w_sat/1', 'ign_len/1', 'autorouting', 'on');
add_line(mdl, 'ign_len/1', 'ign_len_sat/1', 'autorouting', 'on');
add_line(mdl, 'ign_len_sat/1', 'ign_len_int/1', 'autorouting', 'on');
add_line(mdl, 'ign_len_int/1', 'ign_delay/2', 'autorouting', 'on');
add_block('simulink/Sources/From Workspace', [mdl '/ign_noise'], 'VariableName', 'ign_noise_ts', 'SampleTime', 'Ts', ...
          'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', 'Position', [820 360 880 390]);
add_block('simulink/Math Operations/Sum', [mdl '/ign_sum'], 'Inputs', '++', 'Position', [900 290 920 330]);
add_line(mdl, 'split/2', 'ign_delay/1', 'autorouting', 'on');
add_line(mdl, 'ign_delay/1', 'ign_sum/1', 'autorouting', 'on');
add_line(mdl, 'ign_noise/1', 'ign_sum/2', 'autorouting', 'on');
add_block('simulink/Discrete/Discrete State-Space', [mdl '/ign_hyb'], 'A', 'exp(-Ts/ign_tlp)', ...
          'B', '1-exp(-Ts/ign_tlp)', 'C', '1-ign_dyn', 'D', 'ign_dyn', 'InitialCondition', 'ISCS_Tu(2,2)', ...
          'SampleTime', 'Ts', 'Position', [940 290 1000 330]);
add_block('simulink/Discontinuities/Saturation', [mdl '/ign_hyb_sat'], 'UpperLimit', '0', 'LowerLimit', '-90', ...
          'Position', [1020 290 1060 330]);
add_line(mdl, 'ign_sum/1', 'ign_hyb/1', 'autorouting', 'on');
add_line(mdl, 'ign_hyb/1', 'ign_hyb_sat/1', 'autorouting', 'on');
add_line(mdl, 'ign_hyb_sat/1', 'Plant/2', 'autorouting', 'on');

save_system(mdl);   close_system(mdl);
fprintf('written %s\n', dst);
