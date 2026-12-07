function E = ctrl_env()
%CTRL_ENV  Paths and plant data for the controller design tools in this folder (design_lqgi, lin_check, eval_nonlinear).
%   Model: current identification (LinModels_bench.mat: Theta_e, Vm, ...), constants of main.m, ambient data of the bench.
%   Calibrated bench model (Bench_ISCS_Jeremie via replay_bench): extra ignition crank revolution, combustion scatter, NO extra
%   scale factors on k_zeta or Vm (the new identification already contains that correction, see sweep_cal4 on 06.12).
here = fileparts(mfilename('fullpath'));   m3 = fileparts(here);   base = fileparts(m3);
pd = fullfile(base, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep), fullfile(m3,'Jeremie'), here);
E = getEnv();
E.here = here;   E.m3 = m3;   E.Ts = 1e-3;
end

function E = getEnv()
main                                  % runs main.m inside this function, so its 'clear' does not touch the caller
S  = load('LinModels_bench.mat');   Lm = load('LinModel_bench.mat');
E.ident = S.ident;
E.amb   = struct('theta_a',Lm.theta_a_nom, 'p_a',Lm.p_a_nom, 'theta_m',Lm.theta_m_nom, 'p_e',Lm.p_e_nom);
E.k     = constants;
end
