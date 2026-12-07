function A = rules_search(E, opt)
%RULES_SEARCH  Evolutionary search over the LQGI design parameters (design_lqgi) on Jeremie's calibrated model.
%   x = [log10 r1, log10 r2, log10 qw, log10 qobs, log10 K_I (K1), du_nom, w_design, P_design]  (K_I on a log scale since 22:45)
%   viol (must be 0) = hard linear rules of ctrl_rules + load step: every linearly stable design is simulated on the load step of
%     run 12 (1150 W at ~10 s, 105 rad/s, to 14 s); adds max(0, 60 - minimum speed)/10 (manual: never below 50 rad/s, +10 margin).
%     Linearly unstable designs are charged 5.5 for it (else they would escape the penalty).
%   score (compliant designs, opt.nonlinear) = J13 + 5*J12 + 3000*stall + 300*soft   (runs 12, 13 of 30.11, seed 1;
%     soft = distance to the slide guidelines: th ~1-10, ig ~100-1000, observer ~3x faster)
%   Parents: best opt.mu entries by (viol, then score, then soft). Children: Gaussian mutations / blends / some uniform samples.
%   opt.seedX rows are evaluated first. Archive saved every 5 evaluations; stops after opt.tmax s.
arguments
    E struct
    opt.tmax (1,1) double = 280
    opt.file (1,1) string = ""
    opt.mu   (1,1) double = 10
    opt.step (1,1) double = 0.05
    opt.frac_random (1,1) double = 0.1
    opt.nonlinear (1,1) logical = true
    opt.dl (1,1) logical = true
    opt.seedX (:,8) double = zeros(0,8)
    opt.refine (1,1) double = 0          % > 0: run fminsearch from this many distinct best entries instead of the evolution
    opt.wsoft (1,1) double = 0           % refine: weight of the soft guidelines among compliant designs
end
if opt.file == "", opt.file = fullfile(E.here, 'search_course.mat'); end
lo = [-3 -3 -1 -9 -1.7 -45  65    0];          % x(5) = log10(K_I): K_I 0.02..50 (TA: play with K_I)
hi = [ 2  2  3 -1  1.7  -8  140 1500];
if isfile(opt.file), A = load(opt.file).A; else, A = struct([]); end
rng('shuffle');   t0 = tic;   nNew = 0;   iS = 0;
if opt.refine > 0                                   % local Nelder-Mead from distinct good entries, on the full objective
    key = [A.viol]*1e6 + min([A.score], 1e5) + 10*min([A.soft], 100);   [~, o] = sort(key);   st = [];
    for i = o
        if isempty(st) || all(arrayfun(@(j) norm((A(i).x - A(j).x)./(hi - lo)) > 0.02, st)), st(end+1) = i; end %#ok<AGROW>
        if numel(st) >= opt.refine, break, end
    end
    for s = st
        if toc(t0) > opt.tmax, break, end
        fminsearch(@objZ, (A(s).x - lo)./(hi - lo), optimset('MaxIter', 200, 'MaxFunEvals', 400, 'Display','off', 'TolX',1e-4, 'TolFun',1e-5));
    end
end
while toc(t0) < opt.tmax && opt.refine == 0
    if iS < size(opt.seedX,1)
        iS = iS + 1;   x = min(hi, max(lo, opt.seedX(iS,:)));
    elseif isempty(A) || rand < opt.frac_random
        x = lo + (hi - lo).*rand(1, numel(lo));
    else
        P = parents(A, opt.mu);
        x0 = P(randi(numel(P))).x;
        if rand < 0.3 && numel(P) > 1, x1 = P(randi(numel(P))).x;  x0 = x0 + rand*(x1 - x0); end
        x = min(hi, max(lo, x0 + opt.step*(hi - lo).*randn(1, numel(lo)).*(rand(1,numel(lo)) < 0.6)));
    end
    a = evalOne(x, E, opt.nonlinear, opt.dl);
    if isempty(A), A = a; else, A(end+1) = a; end %#ok<AGROW>
    nNew = nNew + 1;
    if mod(nNew, 5) == 0, save(opt.file, 'A'); end
end
save(opt.file, 'A');
ok = [A.viol] == 0;

    function f = objZ(z)
        x = lo + z.*(hi - lo);
        if toc(t0) > opt.tmax, f = 1e3; return, end
        if any(x < lo | x > hi), f = 1e3 + sum(max(0, lo - x) + max(0, x - hi)); return, end
        a = evalOne(x, E, opt.nonlinear, opt.dl);   A(end+1) = a;   nNew = nNew + 1;
        if mod(nNew, 5) == 0, save(opt.file, 'A'); end
        f = a.viol;
        if a.viol == 0, f = -1 + opt.wsoft*a.soft + 1e-4*min(a.score, 1e4); end   % compliant: towards the slide guidelines, then cost
    end
fprintf('rules_search: %d new in %.0f s; archive %d, compliant %d, best viol of the rest %.3f, best compliant score %.0f\n', ...
        nNew, toc(t0), numel(A), sum(ok), min([A(~ok).viol Inf]), min([A(ok).score Inf]));
end

function P = parents(A, mu)
key = [A.viol]*1e6 + min([A.score], 1e5) + 10*min([A.soft], 100);
[~, o] = sort(key);   P = A(o(1:min(mu, numel(o))));
end

function a = evalOne(x, E, doNL, dl)
a = struct('x',x, 'p',[], 'c',[], 'viol',Inf, 'soft',Inf, 'v',[], 'n_unst',NaN, 'mu',NaN, 'wc',NaN, 'mu_all',NaN, 'wc_all',NaN, 'wc105',NaN, ...
           'ratio',NaN, 'th',NaN, 'ig',NaN, 'KI',NaN, 'wmin12',NaN, 'J12',NaN, 'J13',NaN, 'Jt13',NaN, 'Ja13',NaN, 'stall',NaN, 'wmin',NaN, ...
           'ign0',NaN, 'score',Inf, 'time',string(datetime('now')));
p = struct('r1',10^x(1), 'r2',10^x(2), 'qw',10^x(3), 'qobs',10^x(4), 'K1',10^x(5), 'du',x(6), 'w',x(7), 'P',x(8), 'dl',dl);   a.p = p;
try
    c = design_lqgi(p, E);
    if any(~isfinite(c.ISCS_Ad(:))) || any(real(c.poles_fb) >= 0) || any(real(c.poles_obs) >= 0), return, end
    r = ctrl_rules(c, E);
catch
    return
end
a.c = rmfield(c, 'p');
for f = ["viol","soft","v","n_unst","mu","wc","mu_all","wc_all","wc105","ratio","th","ig","KI"], a.(f) = r.(f); end
if a.n_unst == 0
    try
        a.wmin12 = Inf;                                   % worst of: calibrated model, +2 ignition revolutions, kz x2.0 (robustness)
        for vv = 1:(1 + 2*isfield(E, 'robust_ls'))
            if vv == 1, S12 = eval_nonlinear(c, E, runs=12, seed=1, T_cap=14);
            elseif vv == 2, S12 = eval_nonlinear(c, E, runs=12, seed=1, T_cap=14, nrev=2);
            else, S12 = eval_nonlinear(c, E, runs=12, seed=1, T_cap=14, kz=2.0); end
            r12 = S12.R(1);   a.wmin12 = min(a.wmin12, min(r12.w_sim(r12.t_sim > 3)));
            if a.wmin12 < 45, break, end
        end
    catch
        a.wmin12 = 0;
    end
    vn = max(0, 60 - a.wmin12)/10;
else
    vn = 5.5;
end
a.v = [a.v vn];   a.viol = a.viol + vn;
if isfield(E, 'soft_tol'), a.viol = a.viol + max(0, a.soft - E.soft_tol); end   % separation as a constraint (tolerance soft_tol)
if a.viol > 0 || ~doNL, return, end
try
    S = eval_nonlinear(c, E, runs=[12 13], seed=1);
catch
    return
end
a.J12 = S.J(1);  a.J13 = S.J(2);  a.Jt13 = S.J_track(2);  a.Ja13 = S.J_act(2);  a.stall = any(S.stall(:));
wm = inf;  n0 = 0;  nt = 0;
for rr = S.R(:)', k = rr.t_sim > 3;  wm = min(wm, min(rr.w_sim(k)));  n0 = n0 + sum(rr.du_sim(k) >= -0.5);  nt = nt + sum(k); end
a.wmin = wm;   a.ign0 = n0/max(nt,1);
a.score = a.J13 + 5*a.J12 + 3000*a.stall + 300*a.soft;
end
