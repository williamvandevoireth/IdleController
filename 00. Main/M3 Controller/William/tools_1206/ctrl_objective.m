function [f, info] = ctrl_objective(x, E, opt)
%CTRL_OBJECTIVE  Cost of one LQGI parameter set for the search (lower is better).
%   x = [log10(r1), log10(r2), log10(qw), log10(qobs), K1, du_nom, w_design, P_design]
%   Stage 1 (opt.nonlinear = false): linear penalty only. A candidate is "feasible" if the closed loop is stable at every speed/load
%   in opt.speeds x opt.loads for every ignition gain factor in opt.kz (robust to the uncertain k_zeta), with mu = min|1+L| >= opt.mu_req.
%   Stage 2 (opt.nonlinear = true): feasible candidates are flown on the 5 recorded 30.11 profiles on the calibrated nonlinear bench
%   (eval_nonlinear): f = mean cost J + 2000 per stall; infeasible candidates keep a large linear penalty so the search is pushed back.
arguments
    x (1,8) double
    E struct
    opt.nonlinear (1,1) logical = false
    opt.kz (1,:) double = [1 1.6]
    opt.speeds (1,:) double = [70 100 140 200]
    opt.loads (1,:) double = [0 1200]
    opt.mu_req (1,1) double = 0.5
    opt.seed (1,:) double = 1
end
info = struct('feasible',false, 'frac_unstable',1, 'mu_min',NaN, 'wc_max',NaN, 'J',NaN, 'stalls',NaN, 'c',[]);
bound = [-3 3; -3 3; -1 4; -10 -1; 0.1 20; -45 -5; 70 160; 0 2000];      % hard bounds of the search box
if any(x < bound(:,1).' | x > bound(:,2).'), f = 1e6 + 1e3*sum(max(0, bound(:,1).'-x) + max(0, x-bound(:,2).')); return, end
p = struct('r1',10^x(1), 'r2',10^x(2), 'qw',10^x(3), 'qobs',10^x(4), 'K1',x(5), 'du',x(6), 'w',x(7), 'P',x(8));
try
    c = design_lqgi(p, E);
    if any(real(c.poles_fb) >= 0) || any(real(c.poles_obs) >= 0) || any(~isfinite(c.ISCS_Ad(:))), f = 9e5; return, end
    T = lin_check(c, E, kz=opt.kz, speeds=opt.speeds, loads=opt.loads, nrev=1);
catch
    f = 8e5; return
end
info.c = c;   info.frac_unstable = mean(~T.stable);   info.mu_min = min(T.mu);   info.wc_max = max(T.wc);
pen = 4e4*info.frac_unstable + 4e3*mean(max(0, opt.mu_req - T.mu));
info.feasible = info.frac_unstable == 0 && info.mu_min >= opt.mu_req;
if ~opt.nonlinear || pen > 0, f = 1e4 + pen; return, end
S = eval_nonlinear(c, E, kz=opt.kz(1), seed=opt.seed);
info.J = mean(S.J(:));   info.stalls = sum(S.stall(:));   f = S.score + 0.1*max(T.wc);   % small push towards lower crossover
end
