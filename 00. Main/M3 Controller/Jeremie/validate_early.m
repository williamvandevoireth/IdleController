function T = validate_early(cases)
%VALIDATE_EARLY  Independent check of the calibration on the open-loop recordings of the beginning of the semester.
% studentId_0002/0003 and dynamic_0002/0003: ignition fixed at 0 (k_zeta plays no role), throttle moving a lot, no controller
% (open loop: model errors are not amplified by an unstable loop). Same simulation as M2 Identification/Validation.m
% (Engine_Plant, measured u_alpha and du_ign as inputs, measured load and ambient), with the bench parameters
% (LinModels_bench.mat ident) and the manifold volume scaled by each factor in vms (default [1 0.67 0.4]).
% Printed per recording and Vm factor: RMSE of omega_e and p_m, and RMSE of their FAST part (signal minus its 1 s moving
% average), where the manifold volume acts. Figures: measured vs simulated, one per recording.
% cases: rows [Vm factor, Theta_e factor]; a plain vector is read as Vm factors with Theta_e x1.
if nargin < 1, cases = [1 1; 0.67 1; 0.4 1]; end
if isvector(cases) && size(cases,2) ~= 2, cases = [cases(:) ones(numel(cases),1)]; end
here = fileparts(mfilename('fullpath'));   m3 = fileparts(here);   main0 = fileparts(m3);
pd = fullfile(main0, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep), here);
m = getMain();   S = load(fullfile(fileparts(mfilename('fullpath')), 'LinModels_bench_jeremie.mat'));
files = {'studentId_0002','studentId_0003','dynamic_0002','dynamic_0003'};
mdl = 'Engine_Plant';   load_system(mdl);
T = table();
for f = 1:numel(files)
    meas = load(fullfile(main0, '..', 'ISCSData', [files{f} '.mat'])).meas;
    t = meas.time(:);   w_meas = meas.omega_e.signals.values(:);   pm_meas = meas.p_m.signals.values(:);
    figure('Name', ['validate_early: ' files{f}]);   clf
    subplot(2,1,1);  plot(t, w_meas, 'k');  hold on;  grid on;  ylabel('\omega_e [rad/s]');  title(strrep(files{f},'_','\_'));
    subplot(2,1,2);  plot(t, pm_meas, 'k');  hold on;  grid on;  ylabel('p_m [Pa]');  xlabel('t [s]');
    leg = "measured";
    for ic = 1:size(cases,1)
        vm = cases(ic,1);   th = cases(ic,2);
        id = S.ident;   id.Vm = id.Vm*vm;   id.Theta_e = id.Theta_e*th;
        [dat, ini] = runData(meas, m.constants, id);
        sc = m.simcfg;   sc.stop_time = t(end);   sc.omega_meas = 0;
        in = Simulink.SimulationInput(mdl);
        in = in.setModelParameter('SimulationMode','accelerator', 'StopTime',num2str(t(end)), 'EnablePacing','off');
        in = in.setVariable('data',dat).setVariable('init',ini).setVariable('ident',id).setVariable('simcfg',sc) ...
               .setVariable('constants',m.constants).setVariable('limits',m.limits);
        in = in.setExternalInput(dat.ext_in);
        wst = warning('off','all');   out = sim(in);   warning(wst);
        sw = out.logsout.get('omega_e').Values;   sp = out.logsout.get('p_m').Values;
        w  = interp1(sw.Time, sw.Data(:), t);    pm = interp1(sp.Time, sp.Data(:), t);
        fast = @(x) x - movmean(x, 1000);                % part faster than ~1 s
        T = [T; table(string(files{f}), vm, th, rms(w - w_meas), rms(pm - pm_meas), rms(fast(w) - fast(w_meas)), ...
             rms(fast(pm) - fast(pm_meas)), 'VariableNames', {'recording','Vm_factor','Theta_factor','RMSE_w','RMSE_pm','RMSE_w_fast','RMSE_pm_fast'})]; %#ok<AGROW>
        subplot(2,1,1);  plot(t, w);   subplot(2,1,2);  plot(t, pm);   leg(end+1) = sprintf('Vm x%g, Theta x%g', vm, th); %#ok<AGROW>
    end
    subplot(2,1,1);  legend(leg, 'Location', 'best');
    save_fig_temp(gcf, ['validate_early_' files{f}]);
end
disp(T);
fprintf('RMSE_*_fast: error on the part of the signal faster than ~1 s (where the manifold volume acts). Lower is better.\n');
if nargout == 0, clear T, end
end

function [data, init] = runData(meas, c, id)       % same as M2 Identification/Validation.m
data.meas = meas;   data.t = meas.time(:);
data.ext_in = [data.t, meas.u_alpha.signals.values(:), meas.du_ign.signals.values(:)];
init.omega_e0 = meas.omega_e.signals.values(1);   init.p_m0 = meas.p_m.signals.values(1);   init.du_init = meas.du_ign.signals.values(1);
pe1 = meas.p_e.signals.values(1);   Tm1 = meas.T_m.signals.values(1);
lp1 = (c.Vc+c.Vd)/c.Vd - c.Vc/c.Vd*(pe1/init.p_m0)^(1/c.kappa);
init.q_init = init.p_m0*c.Vd/(4*pi*c.R*Tm1)*lp1*(id.gamma0+id.gamma1*init.omega_e0)/(1+1/(c.lambda*c.sigma0));
end

function m = getMain()
main
m = struct('constants',constants, 'limits',limits, 'simcfg',simcfg, 'init',init, 'data',data);
end
