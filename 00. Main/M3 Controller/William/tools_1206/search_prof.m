function A = search_prof(E, opt)
%SEARCH_PROF  Controller search with fresh random profiles (gen_profile) instead of one recorded profile, to avoid overfitting.
%   x = [log10 r1, log10 r2, log10 qw, log10 qobs, log10 K_I, du_nom, w_design, P_design]; design_lqgi with the delay-aware design
%   model of E.mdl (E.mdl.nrev = extra ignition revolutions of the DESIGN model: class A = 1, class B = 2).
%   viol (must be 0): hard linear rules of ctrl_rules (stable 70-200 rad/s x 0/1150 W, mu >= 0.5 and wc <= 4 at the design point,
%     integral action, 12-state format) + load step (run 12 to 14 s): minimum speed >= 60 on the design model and >= 50 on the
%     OTHER ignition-delay hypothesis (nrev 2 for class A, nrev 1 for class B), so the controller survives either.
%   score (viol = 0): eval_profiles on opt.pseeds (new profiles each call) = J + 60*osc + stall/dip penalties, + 100*soft
%     (soft = slide guidelines on the controller gains, weak).  osc = rms oscillation around the 1 s mean speed, J = competition cost.
%   At the start of each call the best opt.mu compliant entries are RESCORED on the new profiles (their old scores belong to other
%   profiles); parents are taken from entries scored on the current profiles only.  Archive file appended, saved every 5 evaluations.
arguments
    E struct
    opt.file (1,1) string
    opt.tmax (1,1) double = 280
    opt.mu (1,1) double = 8
    opt.step (1,1) double = 0.05
    opt.frac_random (1,1) double = 0.1
    opt.pseeds (1,:) double = [1 2 3]
    opt.seedX (:,8) double = zeros(0,8)
    opt.chunk (1,1) double = 1
    opt.lo (1,8) double = [-3 -3 -1 -9 -1.7 -45  65    0]
    opt.hi (1,8) double = [ 2  2  3 -1  1.7  -8  140 1500]
end
if isfile(opt.file), A = load(opt.file).A; else, A = struct([]); end
nrevD = E.mdl.nrev;   nrevO = 3 - nrevD;                         % design hypothesis and the other one (1 <-> 2)
rng('shuffle');   t0 = tic;   nNew = 0;   iS = 0;
if ~isempty(A)                                                    % rescore the best compliant entries on the new profiles
    ok = find([A.viol] == 0);   [~, o] = sort([A(ok).score]);   ok = ok(o(1:min(opt.mu, numel(ok))));
    for i = ok
        S = eval_profiles(A(i).c, E, opt.pseeds);   A(i).score = S.score + 100*A(i).soft;   A(i).J = mean(S.J);   A(i).osc = mean(S.osc);
        A(i).rmse = mean(S.rmse);   A(i).stall = mean(S.stall);   A(i).chunk = opt.chunk;
    end
end
while toc(t0) < opt.tmax
    if iS < size(opt.seedX, 1)
        iS = iS + 1;   x = min(opt.hi, max(opt.lo, opt.seedX(iS,:)));
    elseif isempty(A) || rand < opt.frac_random || ~any([A.chunk] == opt.chunk & [A.viol] == 0)
        if ~isempty(A) && any([A.viol] == 0) && rand < 0.8                    % mutate the best compliant of any chunk
            P = pickParents(A, opt.mu, []);   x0 = P(randi(numel(P))).x;
            x = min(opt.hi, max(opt.lo, x0 + opt.step*(opt.hi - opt.lo).*randn(1,8).*(rand(1,8) < 0.6)));
        else
            x = opt.lo + (opt.hi - opt.lo).*rand(1,8);
        end
    else
        P = pickParents(A, opt.mu, opt.chunk);   x0 = P(randi(numel(P))).x;
        if rand < 0.3 && numel(P) > 1, x1 = P(randi(numel(P))).x;  x0 = x0 + rand*(x1 - x0); end
        x = min(opt.hi, max(opt.lo, x0 + opt.step*(opt.hi - opt.lo).*randn(1,8).*(rand(1,8) < 0.6)));
    end
    a = evalOne(x, E, opt.pseeds, nrevO, opt.chunk);
    if isempty(A), A = a; else, A(end+1) = a; end %#ok<AGROW>
    nNew = nNew + 1;
    if mod(nNew, 5) == 0, save(opt.file, 'A'); end
end
save(opt.file, 'A');
ok = [A.viol] == 0;   cur = ok & [A.chunk] == opt.chunk;
fprintf('search_prof: %d new in %.0f s; archive %d, compliant %d (current chunk %d), best viol of the rest %.3f, best score %.0f\n', ...
        nNew, toc(t0), numel(A), sum(ok), sum(cur), min([A(~ok).viol Inf]), min([A(cur).score Inf]));
end

function P = pickParents(A, mu, chunk)
ok = [A.viol] == 0;
if ~isempty(chunk) && any(ok & [A.chunk] == chunk), ok = ok & [A.chunk] == chunk; end
if ~any(ok)                                                        % no compliant yet: least violation first
    [~, o] = sort([A.viol]);   P = A(o(1:min(mu, numel(o))));   return
end
idx = find(ok);   [~, o] = sort([A(idx).score]);   P = A(idx(o(1:min(mu, numel(o)))));
end

function a = evalOne(x, E, pseeds, nrevO, chunk)
a = struct('x',x, 'p',[], 'c',[], 'viol',Inf, 'soft',Inf, 'v',[], 'n_unst',NaN, 'mu',NaN, 'wc',NaN, 'ratio',NaN, 'th',NaN, 'ig',NaN, 'KI',NaN, ...
           'wmin12',NaN, 'wmin12o',NaN, 'J',NaN, 'osc',NaN, 'rmse',NaN, 'stall',NaN, 'score',Inf, 'chunk',chunk, 'time',string(datetime('now')));
p = struct('r1',10^x(1), 'r2',10^x(2), 'qw',10^x(3), 'qobs',10^x(4), 'K1',10^x(5), 'du',x(6), 'w',x(7), 'P',x(8), 'dl',true);   a.p = p;
try
    c = design_lqgi(p, E);
    if any(~isfinite(c.ISCS_Ad(:))) || any(real(c.poles_fb) >= 0) || any(real(c.poles_obs) >= 0), return, end
    r = ctrl_rules(c, E);
catch
    return
end
a.c = rmfield(c, {'poles_fb','poles_obs','p'});
for f = ["viol","soft","v","n_unst","mu","wc","ratio","th","ig","KI"], a.(f) = r.(f); end
if r.n_unst == 0
    try
        S1 = eval_nonlinear(c, E, runs=12, seed=1, T_cap=14);   a.wmin12 = min(S1.R(1).w_sim(S1.R(1).t_sim > 3));
        S2 = eval_nonlinear(c, E, runs=12, seed=1, T_cap=14, nrev=nrevO);   a.wmin12o = min(S2.R(1).w_sim(S2.R(1).t_sim > 3));
    catch
        a.wmin12 = 0;  a.wmin12o = 0;
    end
    vn = max(0, 60 - a.wmin12)/10 + max(0, 50 - a.wmin12o)/10;
else
    vn = 5.5;
end
a.v = [a.v vn];   a.viol = a.viol + vn;
if a.viol > 0, return, end
try
    S = eval_profiles(c, E, pseeds);
catch
    return
end
a.J = mean(S.J);  a.osc = mean(S.osc);  a.rmse = mean(S.rmse);  a.stall = mean(S.stall);   a.score = S.score + 100*a.soft;
end
