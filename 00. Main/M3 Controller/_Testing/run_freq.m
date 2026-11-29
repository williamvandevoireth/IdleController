%% run_freq.m  -  frequency analysis of one or several controllers: edit the settings, press Run
% Uses freq_analysis.m and linplant.m. Nothing is written to disk unless exportDir is set.
% A bare file name is found in any folder of M3 Controller; otherwise give the full path.

addpath(fileparts(mfilename('fullpath')));

%% ---------------- 1. which controller(s) ----------------
files = {'controller1_William.mat', 'controller2_William.mat', 'controller1_Jeremie.mat'};

%% ---------------- 2. which figures ----------------
plots = ["controller", "compare"];          % overview: use this to compare several controllers
% plots = ["loop", "nyquist", "sens"];      % details of each controller at all speeds and loads (use with ONE file)
% plots = ["noise"];                        % why the throttle jitters
% plots = "none";                           % tables only

%% ---------------- 3. operating points ----------------
speed     = 100;                 % rad/s  operating point of the "compare" and "noise" figures
load_W    = 1200;                % W      0 = load off, 1200 = load on
speeds    = [70 100 140 200];    % rad/s  points of the tables and of the per-controller figures
exportDir = "";                  % e.g. "freq_figures" to save every figure as PNG

%% ---------------- run ----------------
result = freq_analysis(files, plots=plots, speed=speed, load=load_W, speeds=speeds, export=exportDir);

%% ---------------- how to study a controller ----------------
% 1. Table first: every line must be stable with mu >= 0.5. Then look at which operating point is the weakest
%    (usually low speed with load: there the engine itself is slowest, or unstable: column P_unst).
% 2. "nyquist": how close does each curve come to -1, and for which speed? Turning a tuning knob, watch this point move.
% 3. "loop" / "sens": a higher crossover and a lower |S| at low frequency mean a smaller speed dip after a load step;
%    the price is usually a higher |S| peak (less robust) and more |C S| (more throttle jitter).
% 4. "noise": the area where the noise spectrum is large AND |C_th S| is large produces the throttle part of J.
% 5. "controller": the throttle channel has the integrator (slope -20 dB/dec at low frequency); the ignition channel is
%    flat there. A large ignition gain means the controller relies on the ignition path, which none of our recordings
%    has ever excited (du_ign = 0 in all five files).
% 6. Always check the result in the time domain too (run_test, robust_test): the linear analysis knows nothing about
%    actuator limits, integrator wind-up after large reference steps, or the stall.
%
% Tuning knobs of the LQGI design (manual p. 33-36) and what to look at:
%    r1 smaller   -> more throttle action        look at |C_th|, crossover, J_act lin
%    r2 smaller   -> more ignition action        look at |C_ign|, mu with load at low speed
%    qw larger    -> faster speed control        look at crossover, max |S|
%    qobs larger  -> slower observer             look at |C S| at high frequency, mu, delay margin
%    delta_u_nom  -> ignition authority, but the cost factor k_max^2.5 grows
%    design speed / design load                  moves where the controller is most robust
