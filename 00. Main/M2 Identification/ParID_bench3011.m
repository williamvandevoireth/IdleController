%% ParID_bench3011.m  -  re-identify Theta_e and Vm (after the bench session of 2026-11-30)
% On the bench the engine reacted 2-3.5x more to throttle and ignition than our model. Both parameters below only change
% the dynamics, not the steady state, so the rest of ident_fit_bench.mat stays as it is.
%   Theta_e: from the load switches without controller (ISCSData): right after a switch the engine torque has not changed
%            yet, so Theta_e = -(change of load torque) / (change of d(omega)/dt)
%   Vm:      intake manifold alone, driven by the measured throttle and speed, fitted to the measured p_m (bench + ISCSData)
% Then saves ident_fit_bench.mat (old file kept as ident_fit_bench_before3011.mat) and reruns LinNom_bench, LinSweep_bench.
% Expected (Python check, 2026-12-06): Theta_e about 0.117 (was 0.185 kg m^2), Vm about 5.8e-3 (was 7.5e-3 m^3).

%% paths, constants, old parameters
pd = fullfile(fileparts(fileparts(mfilename('fullpath'))), {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep));
main;                                       % starts with clear: define everything else after it
here = fileparts(which('ParID_bench3011'));
c     = constants;
root  = fullfile(here, '..', '..');
bench = fullfile(here, '..', 'M3 Controller', 'TestBench_3011', 'results3011');
old   = load(fullfile(here, 'ident_fit_bench.mat')).ident;
if ~isfile(fullfile(here, 'ident_fit_bench_before3011.mat'))
    ident = old;   save(fullfile(here, 'ident_fit_bench_before3011.mat'), 'ident');
end
sig = @(s) double(s.signals.values(:));

%% Theta_e from the load switches (recordings without controller)
f  = dir(fullfile(root, 'ISCSData', '*.mat'));
Th = [];
for i = 1:numel(f)
    m = load(fullfile(f(i).folder, f(i).name), 'meas').meas;
    t = m.time(:);   w = sig(m.omega_e);   ul = sig(m.u_l);   Pl = sig(m.P_l);
    for j = (find(diff(ul > 0.5) ~= 0) + 1)'
        t0 = t(j);
        if t0 < 1 || t0 > t(end) - 1, continue; end
        a = t >= t0 - 0.4 & t < t0;   b = t >= t0 + 0.08 & t < t0 + 0.35;      % before / just after the switch
        sa = polyfit(t(a), w(a), 1);   sb = polyfit(t(b), w(b), 1);
        dT = (mean(Pl(b)./max(w(b),20)) - mean(Pl(a)./max(w(a),20))) / c.eta_gen;
        ds = sb(1) - sa(1);
        if abs(dT) > 2 && abs(ds) > 1 && -dT/ds > 0, Th(end+1) = -dT/ds; end %#ok<SAGROW>
    end
end
Theta_e = median(Th);
fprintf('Theta_e = %.3f kg m^2 (median of %d load switches, range %.3f-%.3f; was %.3f)\n', Theta_e, numel(Th), min(Th), max(Th), old.Theta_e);

%% Vm from the manifold pressure
seg = {fullfile(bench,'ctrltest_0011.mat'), 70, 90;  fullfile(bench,'ctrltest_0014.mat'), 3, 10;
       fullfile(root,'ISCSData','studentId_0003.mat'), 0, 40;  fullfile(root,'ISCSData','dynamic_0002.mat'), 0, 40};
D = cell(size(seg,1), 1);
for i = 1:size(seg,1)
    m = load(seg{i,1}, 'meas').meas;   t = m.time(:);   k = t >= seg{i,2} & t < seg{i,3};
    D{i} = structfun(@(s) s(k), struct('ua',sig(m.u_alpha), 'w',sig(m.omega_e), 'pm',sig(m.p_m), 'pa',sig(m.p_a), ...
                                       'Ta',sig(m.T_a), 'Tm',sig(m.T_m), 'pe',sig(m.p_e)), 'UniformOutput', false);
end
Vm = fminbnd(@(V) costPm(V, D, old, c), 1e-3, 2e-2, optimset('TolX', 2e-5));
fprintf('Vm      = %.3g m^3 (was %.3g)\n', Vm, old.Vm);

%% save and regenerate the linear models
ident = old;   ident.Theta_e = Theta_e;   ident.Vm = Vm;
save(fullfile(here, 'ident_fit_bench.mat'), 'ident');
fprintf('Saved ident_fit_bench.mat. Now running LinNom_bench and LinSweep_bench ...\n');
LinNom_bench;
LinSweep_bench;

%% helper
function J = costPm(Vm, D, id, c)
% intake manifold alone, measured throttle and speed as inputs; error of p_m without its slow part (2 s moving mean)
Ts = 1e-3;   fr = 1/(1 + 1/(c.lambda*c.sigma0));   J = 0;
for i = 1:numel(D)
    d = D{i};   n = numel(d.pm);   pm = d.pm(1);   s = zeros(n,1);
    for k = 1:n
        s(k) = pm;   r = pm/d.pa(k);
        if r < 0.5, psi = 1/sqrt(2); else, psi = sqrt(max(2*r*(1-r), 0)); end
        ma = (id.alpha0 + id.alpha1*d.ua(k)) * d.pa(k)/sqrt(c.R*d.Ta(k)) * psi;
        lp = (c.Vc + c.Vd)/c.Vd - c.Vc/c.Vd*(d.pe(k)/pm)^(1/c.kappa);
        mb = 0.5*pm/(c.R*d.Tm(k)) * lp * (id.gamma0 + id.gamma1*d.w(k)) * c.Vd*d.w(k)/(2*pi) * fr;
        pm = pm + Ts*c.R*d.Tm(k)/Vm*(ma - mb);
    end
    e = (d.pm - movmean(d.pm, 2000)) - (s - movmean(s, 2000));
    J = J + sum(e(2001:end).^2);
end
end
