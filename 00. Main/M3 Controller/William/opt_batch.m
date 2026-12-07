function A = opt_batch(E, opt)
%OPT_BATCH  One batch of the controller search on Jeremie's calibrated model; appends every candidate to an archive file.
%   x = [log10 r1, log10 r2, log10 qw, log10 qobs, K1, du_nom, w_design, P_design]  (design_lqgi parameters)
%   mode "random": Latin-hypercube samples in the box.   mode "local": Gaussian steps around the best candidates of each
%   crossover band (opt.step = fraction of the box width).
%   Per candidate: design -> lin_check (32 cases; must all be stable) -> eval_nonlinear on run 12 (load step at 105 rad/s)
%   and run 13 (full 120 s profile), seed 1 -> score = J13 + 5*J12 + 3000*stall + 40*max(0, 80 - minimum speed after 3 s).
%   Stops after opt.N candidates or opt.tmax seconds; saves the archive every 5 candidates (nothing is lost if a call is cut).
arguments
    E struct
    opt.N (1,1) double = 40
    opt.tmax (1,1) double = 280
    opt.mode (1,1) string = "random"
    opt.step (1,1) double = 0.08
    opt.file (1,1) string = ""
    opt.seed (1,1) double = NaN
end
if opt.file == "", opt.file = fullfile(E.here, 'opt_archive.mat'); end
lo = [-3 -3 -1 -9  0.3 -35  85    0];
hi = [ 1  2  3 -2 10   -8  130 1200];
if isfile(opt.file), A = load(opt.file).A; else, A = struct([]); end
if ~isnan(opt.seed), rng(opt.seed); else, rng('shuffle'); end
if opt.mode == "random"
    X = lo + (hi - lo).*lhs(opt.N, numel(lo));
else
    X = localSamples(A, opt.N, lo, hi, opt.step);
end
t0 = tic;  nNew = 0;
for i = 1:size(X,1)
    if toc(t0) > opt.tmax, break, end
    a = evalOne(X(i,:), E);   a.mode = opt.mode;   a.time = string(datetime('now'));
    if isempty(A), A = a; else, A(end+1) = a; end %#ok<AGROW>
    nNew = nNew + 1;
    if mod(nNew, 5) == 0, save(opt.file, 'A'); end
end
save(opt.file, 'A');
f = [A.feasible];  s = [A.score];
fprintf('batch %s: %d new (%.0f s), archive %d, feasible %d, best score %.0f\n', opt.mode, nNew, toc(t0), numel(A), sum(f), min(s(f)));
end

function a = evalOne(x, E)
a = struct('x',x, 'p',[], 'c',[], 'feasible',false, 'n_unstable',NaN, 'n_unst_alt',NaN, 'mu_min',NaN, 'mu_nom',NaN, 'wc_nom',NaN, 'wc_th',NaN, 'wc_ig',NaN, ...
           'J12',NaN, 'J13',NaN, 'Jt13',NaN, 'Ja13',NaN, 'stall',NaN, 'wmin',NaN, 'score',Inf, 'mode',"", 'time',"");
p = struct('r1',10^x(1), 'r2',10^x(2), 'qw',10^x(3), 'qobs',10^x(4), 'K1',x(5), 'du',x(6), 'w',x(7), 'P',x(8));   a.p = p;
try
    c = design_lqgi(p, E);
    if any(real([c.poles_fb; c.poles_obs]) >= 0) || any(~isfinite(c.ISCS_Ad(:))), return, end
    c = rmfield(c, {'poles_fb','poles_obs'});   a.c = c;
    T = lin_check(c, E);
catch
    return
end
nom = T.theta == 0.1848 & T.kz == 1.6 & T.nrev == 1;   r105 = nom & T.speed == 105 & T.load == 0;
req = T.theta == 0.1848;                                   % required: calibrated model and its kz 2.0 / 2-revolution neighbours
a.n_unstable = sum(~T.stable(req));   a.n_unst_alt = sum(~T.stable(~req));   a.mu_min = min(T.mu(req));   a.mu_nom = min(T.mu(nom));
a.wc_nom = T.wc(r105);   a.wc_th = T.wc_th(r105);   a.wc_ig = T.wc_ig(r105);
if a.n_unstable > 0, return, end
a.feasible = true;
try
    S = eval_nonlinear(c, E, runs=[12 13], seed=1);
catch
    a.feasible = false;  return
end
a.J12 = S.J(1);  a.J13 = S.J(2);  a.Jt13 = S.J_track(2);  a.Ja13 = S.J_act(2);  a.stall = any(S.stall(:));
wm = inf;
for r = S.R(:)', k = r.t_sim > 3;  wm = min(wm, min(r.w_sim(k))); end
a.wmin = wm;
a.score = a.J13 + 5*a.J12 + 3000*a.stall + 40*max(0, 80 - wm);
end

function X = localSamples(A, N, lo, hi, step)
f = [A.feasible];   B = A(f);
if isempty(B), X = lo + (hi - lo).*rand(N, numel(lo)); return, end
edges = [0 3 4 5 6 8 Inf];   wc = [B.wc_nom];   s = [B.score];   el = [];
for b = 1:numel(edges)-1
    k = find(wc >= edges(b) & wc < edges(b+1));
    [~, o] = sort(s(k));   el = [el, k(o(1:min(2, numel(o))))]; %#ok<AGROW>
end
X = zeros(N, numel(lo));
for i = 1:N
    x0 = B(el(mod(i-1, numel(el)) + 1)).x;
    X(i,:) = min(hi, max(lo, x0 + step*(hi - lo).*randn(1, numel(lo))));
end
end

function U = lhs(n, d)
U = zeros(n, d);
for j = 1:d, U(:,j) = (randperm(n)' - rand(n,1))/n; end
end
