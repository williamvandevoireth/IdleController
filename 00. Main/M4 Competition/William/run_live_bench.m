%% run_live_bench.m  -  interactive test on the calibrated bench model: edit the settings, press Run
% Same window as M3 Controller/_Testing/run_live.m, but the plant is the model fitted on the 07.12 bench runs, with per-revolution
% noise and a load that builds up like the real generator (slowly at low speed). See live_bench.m for details.
here = fileparts(mfilename('fullpath'));   addpath(here);

%% ---------------- settings ----------------
ctrlFile = fullfile(here, '..', 'Best candidates', 'controller1.mat');
%ctrlFile = fullfile(here, '..', 'Best candidates', 'controller2.mat');
rand_on  = [4 12];          % s   random load: how long it stays on  (min max)
rand_off = [4 12];          % s   random load: how long it stays off (min max)
window   = 40;              % s   width of the sliding time window of the graphs
seed     = 1;               %     noise seed
noise    = true;            %     false = no torque / ignition / speed noise

%% ---------------- run ----------------
live_bench(ctrlFile, rand_on=rand_on, rand_off=rand_off, window=window, seed=seed, noise=noise);
