%% open_loop_theta_check.m  -  does Theta_e = 0.117 (new ParID) fail on the open-loop recordings?  (Jeremie's claim, 2026-12-06)
% Simulates the four recordings WITHOUT controller in ISCSData (ignition fixed at 0, throttle and load as measured) with Engine_Plant
% (physical model of Milestone 1, simulated speed) for
%   old   = ident_fit_bench_before3011.mat  (Theta 0.1848, Vm 7.5e-3)
%   new   = ident_fit_bench.mat             (Theta 0.1171, Vm 5.783e-3)
%   scan  = new identification with only Theta_e replaced (values below)  -> shows which Theta the open-loop trajectories prefer
% Prints RMSE of omega_e [rad/s] per recording and over all, and whether the simulation stalls (speed < 30 rad/s) where the engine did not.
% Read-only: does not change any file or model.

here = fileparts(mfilename('fullpath'));
base = fileparts(fileparts(fileparts(here)));                                  % .../00. Main  (here = .../00. Main/M3 Controller/William)
pd = fullfile(base, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep));
main;
base = fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));       % recompute after main cleared the workspace
m2   = fullfile(base, 'M2 Identification');
c    = constants;  sc0 = simcfg;
IDold = load(fullfile(m2, 'ident_fit_bench_before3011.mat')).ident;
IDnew = load(fullfile(m2, 'ident_fit_bench.mat')).ident;
thetas = [0.10 0.1171 0.14 0.16 0.1848 0.21 0.25];
files  = {'studentId_0002','studentId_0003','dynamic_0002','dynamic_0003'};
dataDir = fullfile(fileparts(which('main')), '..', '..', 'ISCSData');
mdl = 'Engine_Plant';  load_system(mdl);

cases = {'old (0.1848, Vm 7.5e-3)', IDold};
cases(end+1,:) = {'new (0.1171, Vm 5.78e-3)', IDnew};
for th = thetas
    id = IDnew;  id.Theta_e = th;   cases(end+1,:) = {sprintf('new Vm, Theta %.4f', th), id}; %#ok<SAGROW>
end
R = nan(size(cases,1), numel(files));  S = false(size(R));
for f = 1:numel(files)
    meas = load(fullfile(dataDir, [files{f} '.mat'])).meas;   t = meas.time(:);
    wm = meas.omega_e.signals.values(:);
    [dat, ini] = runData(meas, c);
    for k = 1:size(cases,1)
        id = cases{k,2};  sc = sc0;  sc.stop_time = t(end);  sc.omega_meas = 0;
        ini2 = ini;  ini2.q_init = qInit(meas, c, id);
        in = Simulink.SimulationInput(mdl);
        in = in.setModelParameter('SimulationMode','accelerator', 'StopTime',num2str(t(end)), 'EnablePacing','off');
        in = in.setVariable('data',dat).setVariable('init',ini2).setVariable('ident',id).setVariable('simcfg',sc);
        in = in.setExternalInput(dat.ext_in);
        try
            out = sim(in);  sw = out.logsout.get('omega_e').Values;
            w = interp1(sw.Time, sw.Data(:), t, 'linear', 'extrap');
            R(k,f) = rms(w - wm);   S(k,f) = min(w) < 30 && min(wm) >= 30;
        catch ME
            fprintf('  %s on %s failed: %s\n', cases{k,1}, files{f}, strtok(ME.message, newline));
        end
    end
    fprintf('done %s\n', files{f});
end
fprintf('\nRMSE of omega_e [rad/s], simulation without controller vs recording ("*" = simulation stalls, engine did not)\n');
fprintf('%-26s', 'model'); fprintf(' %15s', files{:}); fprintf(' %9s\n', 'mean');
for k = 1:size(cases,1)
    fprintf('%-26s', cases{k,1});
    for f = 1:numel(files), fprintf(' %14.1f%s', R(k,f), ternary(S(k,f), '*', ' ')); end
    fprintf(' %9.1f\n', mean(R(k,:), 'omitnan'));
end

function [data, init] = runData(meas, c)
    data.meas   = meas;  data.t = meas.time(:);
    data.ext_in = [data.t, meas.u_alpha.signals.values(:), meas.du_ign.signals.values(:)];
    init.omega_e0 = meas.omega_e.signals.values(1);  init.p_m0 = meas.p_m.signals.values(1);  init.du_init = meas.du_ign.signals.values(1);
    init.q_init = 0; %#ok<NASGU>
end
function q = qInit(meas, c, id)
    p0 = meas.p_m.signals.values(1);  w0 = meas.omega_e.signals.values(1);  pe1 = meas.p_e.signals.values(1);  Tm1 = meas.T_m.signals.values(1);
    lp1 = (c.Vc+c.Vd)/c.Vd - c.Vc/c.Vd*(pe1/p0)^(1/c.kappa);
    q = p0*c.Vd/(4*pi*c.R*Tm1)*lp1*(id.gamma0+id.gamma1*w0)/(1+1/(c.lambda*c.sigma0));
end
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
