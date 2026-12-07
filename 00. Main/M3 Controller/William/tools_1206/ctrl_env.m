function E = ctrl_env()
%CTRL_ENV  Paths and data for the controller design tools in William/ (design_lqgi, ctrl_rules, lin_check, eval_nonlinear, ...).
%   The model we design and evaluate on = Jeremie's calibrated model (agreed 2026-12-06):
%     identified parameters, Theta_e = 0.1848 kg m^2 (pinned by the open-loop recordings, open_loop_theta_check.m),
%     Vm = 5.8e-3 m^3, k_zeta x1.6, +1 crank revolution of ignition delay, combustion scatter 3 degCA.
%   E.identJ : that parameter set, in ABSOLUTE values (used by the linear tools).
%   E.mdl    : the options for replay_bench (nonlinear tool). theta_scale and vm_scale are computed from the file replay_bench
%              actually loads, so they stay right whichever base file it uses:
%              since Jeremie's commit 30ccf47 (06.12, 19:21) that is Jeremie/LinModels_bench_jeremie.mat (Theta 0.1848,
%              Vm 7.51e-3), before it was M3 Controller/LinModels_bench.mat (Theta 0.1171, Vm 5.783e-3).
here = fileparts(mfilename('fullpath')); m3 = fileparts(fileparts(here)); base = fileparts(m3);
pd = fullfile(base, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep), fullfile(m3,'Jeremie'), here);
warning('off', 'Simulink:Engine:MdlFileShadowedByFile');
E = getEnv(); E.here = here; E.m3 = m3; E.Ts = 1e-3;
E.theta_J = 0.1848;   E.vm_J = 5.783e-3;
% base file of replay_bench (read its source so that a future change is followed automatically)
src = fileread(fullfile(m3, 'Jeremie', 'replay_bench.m'));
if contains(src, 'LinModels_bench_jeremie.mat'), E.replay_base = fullfile(m3, 'Jeremie', 'LinModels_bench_jeremie.mat');
else, E.replay_base = which('LinModels_bench.mat'); end
Sb = load(E.replay_base);   E.ident_replay = Sb.ident;
E.identJ = Sb.ident;   E.identJ.Theta_e = E.theta_J;   E.identJ.Vm = E.vm_J;
E.mdl = struct('kz',1.6, 'nrev',1, 'sigma',3, 'vm_scale',E.vm_J/Sb.ident.Vm, 'theta_scale',E.theta_J/Sb.ident.Theta_e);
% guard: the base must differ from the ParID file only in Theta_e and Vm
f = setdiff(fieldnames(E.ident), {'Theta_e','Vm'});
d = f(cellfun(@(n) isfield(Sb.ident,n) && abs(E.ident.(n) - Sb.ident.(n)) > 1e-9*max(1,abs(E.ident.(n))), f));
if ~isempty(d), warning('ctrl_env: replay base differs from LinModels_bench.mat in %s', strjoin(d, ', ')); end
E.ident_diff = d;
end
function E = getEnv()
main
S = load('LinModels_bench.mat'); Lm = load('LinModel_bench.mat');
E.ident = S.ident;
E.amb = struct('theta_a',Lm.theta_a_nom,'p_a',Lm.p_a_nom,'theta_m',Lm.theta_m_nom,'p_e',Lm.p_e_nom);
E.k = constants;
end
