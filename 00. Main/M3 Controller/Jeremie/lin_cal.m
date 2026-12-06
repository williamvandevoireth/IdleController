function L = lin_cal(ws, du, kz_scale, vm_scale, kz_dyn)
%LIN_CAL  Linearization of Engine_Plant_Norm at speed ws [rad/s] and nominal ignition du [degCA], with the calibration factors
% kz_scale (k_zeta) and vm_scale (Vm). Cached in LinModels_cal_Jeremie.mat (shared with check_controller). About 40 s if not cached.
% kz_dyn (optional, default kz_scale): k_zeta factor of the DYNAMIC ignition gain. Step 2h (06.12): the static means of 30.11
% fit k_zeta x1 (operating point, u_alpha_nom), the oscillations need x1.6 (gain of the ignition path). The operating point
% and the linearization use kz_scale; the ignition input columns (B(:,2), D(:,2)) are then multiplied by kz_dyn/kz_scale.
here = fileparts(mfilename('fullpath'));   m3 = fileparts(here);   main0 = fileparts(m3);
pd = fullfile(main0, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep), here);
cacheFile = fullfile(here, 'LinModels_cal_Jeremie.mat');
LM = struct([]);   if isfile(cacheFile), LM = load(cacheFile).LM; end
if nargin < 5, kz_dyn = kz_scale; end
if ~isempty(LM)
    hit = find(abs([LM.omega_target] - ws) < 0.5 & [LM.delta_u_nom] == du & [LM.kz_scale] == kz_scale & [LM.vm_scale] == vm_scale, 1);
    if ~isempty(hit), L = dynScale(LM(hit), kz_dyn); return, end
end
fprintf('linearizing at %g rad/s, %g degCA (k_zeta x%g, Vm x%g) ...\n', ws, du, kz_scale, vm_scale);
m = getMain();   S = load(fullfile(fileparts(mfilename('fullpath')), 'LinModels_bench_jeremie.mat'));
idn = S.ident;   idn.Vm = idn.Vm*vm_scale;   cst = m.constants;   cst.k_zeta = cst.k_zeta*kz_scale;
assignin('base', 'constants', cst);   assignin('base', 'limits', m.limits);   assignin('base', 'data', m.data);
data = m.data;
theta_a_nom = mean(data.meas.T_a.signals.values);   p_a_nom = mean(data.meas.p_a.signals.values);
theta_m_nom = mean(data.meas.T_m.signals.values);   p_e_nom = mean(data.meas.p_e.signals.values);
V = struct('ident',idn,'theta_a_nom',theta_a_nom,'p_a_nom',p_a_nom,'theta_m_nom',theta_m_nom,'p_e_nom',p_e_nom,'delta_u_nom',du);
f = fieldnames(V);  for i = 1:numel(f), assignin('base', f{i}, V.(f{i})); end
model = 'Engine_Plant_SteadyState';  model_norm = 'Engine_Plant_Norm';
load_system(model);  set_param(model,'StopTime','90');  load_system(model_norm);
for name = {'omega_e','mdot_beta','p_m'}
    ln = find_system(model,'FindAll','on','Type','line','Name',name{1});
    set_param(get_param(ln(1),'SrcPortHandle'),'DataLogging','on');
end
u_alpha_nom = fzero(@(u) ssRun(model,u) - ws, [0.3 8], optimset('TolX',1e-5));
[omega_e_nom, mdot_beta_nom, p_m_nom] = ssRun(model, u_alpha_nom);
Q_nom = mdot_beta_nom/omega_e_nom;
tau_IPS = 2*pi/omega_e_nom;  tau_seg = 2*pi/(5*omega_e_nom);
[num1,den1] = pade(tau_IPS,4);  [A1,B1,C1,D1] = tf2ss(num1,den1);
[num2,den2] = pade(tau_seg,4);  [A2,B2,C2,D2] = tf2ss(num2,den2);
x0_1 = -A1\B1;   x0_2 = -A2\B2;
V = struct('u_alpha_nom',u_alpha_nom,'omega_e_nom',omega_e_nom,'p_m_nom',p_m_nom,'Q_nom',Q_nom, ...
           'A1',A1,'B1',B1,'C1',C1,'D1',D1,'x0_1',x0_1,'A2',A2,'B2',B2,'C2',C2,'D2',D2,'x0_2',x0_2);
f = fieldnames(V);  for i = 1:numel(f), assignin('base', f{i}, V.(f{i})); end
[~,x0] = feval(model_norm,[],[],[],'sizes');
[A,B,C,D] = linmod(model_norm, x0, [1;1]);
L = struct('A',A,'B',B,'C',C,'D',D,'omega_e_nom',omega_e_nom,'u_alpha_nom',u_alpha_nom,'delta_u_nom',du, ...
           'p_m_nom',p_m_nom,'Q_nom',Q_nom,'omega_target',ws,'kz_scale',kz_scale,'vm_scale',vm_scale);
if isempty(LM), LM = L; else, LM(end+1) = L; end
save(cacheFile, 'LM');
L = dynScale(L, kz_dyn);
end

function L = dynScale(L, kz_dyn)
% cached models are stored at the static calibration; the dynamic ignition gain is applied on return
f = kz_dyn/L.kz_scale;   L.B(:,2) = L.B(:,2)*f;   L.D(:,2) = L.D(:,2)*f;   L.kz_dyn = kz_dyn;
end

function [w, mb, pm] = ssRun(model, u)
in  = Simulink.SimulationInput(model);   in = in.setVariable('u_alpha_nom', u);
wst = warning('off', 'all');   out = sim(in);   warning(wst);   % hides the harmless 'zero delay at start' warnings of the shared model
s   = out.logsout.get('omega_e').Values;   w = mean(s.Data(s.Time >= s.Time(end)-10));
m1  = out.logsout.get('mdot_beta').Values;  mb = mean(m1.Data(m1.Time >= m1.Time(end)-10));
p1  = out.logsout.get('p_m').Values;        pm = mean(p1.Data(p1.Time >= p1.Time(end)-10));
end

function m = getMain()
main
m = struct('constants',constants, 'limits',limits, 'simcfg',simcfg, 'init',init, 'data',data);
end
