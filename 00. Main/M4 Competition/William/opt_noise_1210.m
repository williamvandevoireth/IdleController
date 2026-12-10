%% opt_noise_1210.m  -  last controller search before the hand-in, on the calibrated model + noise (data/calibration.mat)
% Design: design_lqgi (delay-aware), x = [log10 r1, log10 r2, log10 qw, log10 qobs, log10 K_I, du_nom, w_design, P_design, nrev].
% Training score: mean J over 5 model variants x 4 profiles (07.12 bench profile + gen_profile seeds 1-3), with per-revolution noise,
%   + penalties for speed below 60 rad/s and stalls (< 50).
% Gate (only for candidates that would enter the top list): freq_analysis on the discrete matrices: stable, min|1+L| >= 0.3, DM >= 0.1 s.
% Final check on UNSEEN profiles (gen_profile seeds 11-22, other noise seeds) against controller1 and controller2 (D).
% Writes nothing into submit/: the best candidate goes to alternatives/opt1210_best.mat. Runs about opt_min minutes.
if ~exist('opt_min', 'var'), opt_min = 40; end
here = fileparts(mfilename('fullpath'));   m3 = fullfile(here, '..', '..', 'M3 Controller');
addpath(fullfile(here, 'tools'), fullfile(m3, '_Testing'), fullfile(m3, 'William', 'tools_1206'));
E = ctrl_env();
F = load(fullfile(here, 'data', 'calibration.mat'));
logf = fopen(fullfile(here, 'data', 'opt_noise_1210_log.txt'), 'w');   lg = @(varargin) fprintf(logf, varargin{:});

% profiles (ambient values of the 07.12 bench session)
m = load(fullfile(m3, 'Testbench_0712', 'ctrltest_0073.mat')).meas;   g = @(s) double(m.(s).signals.values(:));
amb = [mean(g('T_a')) mean(g('p_a')) mean(g('T_m')) mean(g('p_e'))];
Tr = mkprof(g('omega_e_desired'), g('u_l').*g('P_l'), amb, F.nzp, 1);
for s = 1:3, P = gen_profile(s);  Tr(end+1) = mkprof(P.wref, P.Pl, amb, F.nzp, 100+s); end %#ok<SAGROW>
Va = Tr([]);
for s = 11:22, P = gen_profile(s);  Va(end+1) = mkprof(P.wref, P.Pl, amb, F.nzp, 300+s); end %#ok<SAGROW>

% baselines
c1 = load(fullfile(here, 'submit', 'controller1.mat'));   c2 = load(fullfile(here, 'submit', 'controller2.mat'));
f1 = evalc_(c1, F, Tr);   f2 = evalc_(c2, F, Tr);
lg('training score: controller1 %.1f, controller2 %.1f\n', f1, f2);

% search
lo = [-3 -3 -1 -9 -1.7 -45  65    0 1];
hi = [ 2  2  3 -1  1.7  -8 140 1500 2];
M = load(fullfile(m3, 'William', 'controllers', 'Controllers_1207', 'manifest_1207.mat')).M;
X0 = zeros(0, 9);
for i = 1:numel(M), X0(end+1,:) = [M(i).x(1:8), 1 + strcmp(M(i).cls, 'B')]; end %#ok<SAGROW>
rng(1210);   t0 = tic;   A = struct('x', {}, 'f', {}, 'fp', {}, 'ok', {}, 'mu', {}, 'DM', {}, 'wc', {}, 'c', {});   nEval = 0;   nGate = 0;
while toc(t0) < opt_min*60
    if nEval < size(X0, 1)
        x = X0(nEval+1, :);
    elseif numel(A) < 5 || rand < 0.15
        x = lo + (hi - lo).*rand(1, 9);   x(9) = round(x(9));
    else
        [~, o] = sort([A.fp]);   par = A(o(randi(min(6, numel(A))))).x;
        x = par + 0.04*(hi - lo).*randn(1, 9);   x(9) = par(9);   if rand < 0.1, x(9) = 3 - par(9); end
        x = min(hi, max(lo, x));
    end
    nEval = nEval + 1;
    c = design_x(x, E);   if isempty(c), continue, end
    f = evalc_(c, F, Tr);
    if f >= 1e4, continue, end
    nGate = nGate + 1;
    try, R = fa_(strip(c)); catch, continue, end
    if ~R.stable, continue, end
    ok = R.mu >= 0.3 && R.DM >= 0.1;
    fp = f + 2000*max(0, 0.3 - R.mu) + 2000*max(0, 0.1 - R.DM);          % parent ranking: pushed towards the gate
    A(end+1) = struct('x', x, 'f', f, 'fp', fp, 'ok', ok, 'mu', R.mu, 'DM', R.DM, 'wc', R.wc, 'c', strip(c)); %#ok<SAGROW>
    if ok && f <= min([A([A.ok]).f], [], 'all')
        lg('%6.0f s  eval %d  gate %d  new best f %.1f  mu %.2f  DM %.0f ms  du %.1f  w %.0f\n', toc(t0), nEval, nGate, f, R.mu, 1e3*R.DM, x(6), x(7));
    end
    if mod(nGate, 20) == 0, save(fullfile(here, 'data', 'opt_noise_1210.mat'), 'A', 'f1', 'f2'); end
end
A = A([A.ok]);
lg('search done: %d designs, %d gated, %d accepted\n', nEval, nGate, numel(A));

% final check on unseen profiles: top 5 + both submission files
[~, o] = sort([A.f]);   o = o(1:min(5, numel(o)));
C = [{c1, c2}, {A(o).c}];   nm = [{'controller1', 'controller2 (D)'}, arrayfun(@(k) sprintf('cand%d', k), 1:numel(o), 'UniformOutput', false)];
lg('\nUNSEEN: 12 profiles x 5 variants\n%-16s %7s %7s %7s %6s %6s %6s %7s\n', 'name', 'train', 'meanJ', 'medJ', 'stall', 'minw', 'mu', 'DM ms');
U = struct();
for k = 1:numel(C)
    [fv, J, wmin] = evalc_(C{k}, F, Va, false);
    R = fa_(C{k});
    if k <= 2, ft = [f1 f2]; ft = ft(k); else, ft = A(o(k-2)).f; end
    U(k).name = nm{k}; U(k).train = ft; U(k).meanJ = mean(J(:)); U(k).medJ = median(J(:)); U(k).stalls = sum(wmin(:) < 50);
    U(k).minw = min(wmin(:)); U(k).mu = R.mu; U(k).DM = R.DM; U(k).score = fv;
    lg('%-16s %7.1f %7.1f %7.1f %6d %6.1f %6.2f %7.0f\n', nm{k}, ft, U(k).meanJ, U(k).medJ, U(k).stalls, U(k).minw, R.mu, 1e3*R.DM);
end
save(fullfile(here, 'data', 'opt_noise_1210.mat'), 'A', 'f1', 'f2', 'U', 'C', 'nm');
if numel(C) > 2
    [~, b] = min([U(3:end).score]);   b = b + 2;   cb = C{b};
    save(fullfile(here, 'alternatives', 'opt1210_best.mat'), '-struct', 'cb');
    lg('best candidate %s saved to alternatives/opt1210_best.mat\n', nm{b});
end
fclose(logf);
type(fullfile(here, 'data', 'opt_noise_1210_log.txt'));

function P = mkprof(ref, Pl, amb, nzp, seed)
P = struct('ref', ref(:), 'Pl', Pl(:), 'amb', amb);
[P.me, P.ig, P.tq] = noisegen(P.ref, nzp, seed);
end

function c = design_x(x, E)
p = struct('r1',10^x(1), 'r2',10^x(2), 'qw',10^x(3), 'qobs',10^x(4), 'K1',10^x(5), 'du',x(6), 'w',x(7), 'P',x(8), 'dl',true);
E.mdl.nrev = x(9);
try
    c = design_lqgi(p, E);
    if any(real(c.poles_fb) >= 0) || any(real(c.poles_obs) >= 0) || any(~isfinite(c.ISCS_Ad(:))), c = []; end
catch
    c = [];
end
end

function c = strip(c)
c = struct('ISCS_Ad', c.ISCS_Ad, 'ISCS_Bd', c.ISCS_Bd, 'ISCS_Cd', c.ISCS_Cd, 'ISCS_Dd', c.ISCS_Dd, 'ISCS_Tu', c.ISCS_Tu, 'ISCS_Ty', c.ISCS_Ty);
end

function [f, J, wmin] = evalc_(c, F, Pr, early)
% mean J over model variants x profiles, + penalties; early exit on a stall of the nominal variant
if nargin < 4, early = true; end
nv = size(F.variants, 1);   J = nan(nv, numel(Pr));   wmin = J;
for p = 1:numel(Pr)
    for v = 1:nv
        S = runsim(c, F.variants(v,:), F.G, Pr(p), Pr(p).me, Pr(p).ig, Pr(p).tq);
        J(v,p) = S.J;   wmin(v,p) = S.wmin;
        if early && v == 1 && S.wmin < 50, f = 1e5 - S.wmin; return, end
    end
end
f = mean(J(:)) + 8*sum(max(0, 60 - wmin(:))) + 500*sum(wmin(:) < 50);
end
