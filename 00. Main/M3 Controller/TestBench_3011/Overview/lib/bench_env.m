function [E, mk] = bench_env(main0)
% Environment for the fast bench: identified parameters, constants, ambient conditions, time base and recorded noise.
S = load('LinModels_bench.mat');   Lm = load('LinModel_bench.mat');
[k, t] = getK();
E.ident = S.ident;  E.k = k;
E.amb = struct('theta_a',Lm.theta_a_nom, 'p_a',Lm.p_a_nom, 'theta_m',Lm.theta_m_nom, 'p_e',Lm.p_e_nom);
q = load(fullfile(main0,'..','ISCSData','studentId_0002.mat')).meas;
wq = q.omega_e.signals.values(:);  N = numel(t);
mk.t = t;  mk.noise0 = wq(1:N) - movmean(wq(1:N),200);
end
function [k,t] = getK()
main                      % main.m starts with clear; it runs inside this function only
k = constants;  t = data.meas.time(:);
end
