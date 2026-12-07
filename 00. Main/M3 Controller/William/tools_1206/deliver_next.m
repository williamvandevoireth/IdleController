function msg = deliver_next(E, opt)
%DELIVER_NEXT  Validate the best not-yet-delivered candidates of the search archives on NEW profiles and save at most ONE controller
%   to Controllers_1207/ (c11, c12, ...), named like _Testing/rename_controllers.m (cNN_du.._w.._th.._ig.._wc.._KI...).
%   Hold-out: gen_profile seeds 1001..1006 (never used in a search), on BOTH ignition-delay hypotheses (1 and 2 revolutions).
%   A candidate is delivered only if it never stalls and never drops below 55 rad/s in any of the 12 hold-out simulations; among the
%   top opt.k distinct candidates the best hold-out score is taken.  hold-out score = mean J (both models) + 60*mean osc + dip penalty.
%   manifest_1207.csv gets one row per controller: design model class, parameters, hold-out numbers.  STATUS_1207.md is rewritten.
arguments
    E struct
    opt.files (1,:) string = ["prof_A.mat","prof_B.mat"]
    opt.k (1,1) double = 4
    opt.seeds (1,:) double = 1001:1006
    opt.target (1,1) double = 10
    opt.win (1,4) double = [0 1000 -100 100]      % only candidates with w_design in [w1 w2] and du_nom in [du1 du2]
end
out = fullfile(E.here, '..', 'controllers', 'Controllers_1207');   if ~isfolder(out), mkdir(out); end
mf = fullfile(out, 'manifest_1207.mat');
if isfile(mf), M = load(mf).M; else, M = struct('x',{},'name',{},'cls',{}); end
cand = [];
for f = opt.files
    fp = fullfile(E.here, f);   if ~isfile(fp), continue, end
    B = load(fp).A;   cls = extractBetween(f, "prof_", ".mat");
    B = B([B.viol] == 0 & isfinite([B.score]));   if isempty(B), continue, end
    for i = 1:numel(B), B(i).cls = char(cls); end
    if isempty(cand), cand = B; else, cand = [cand, B]; end %#ok<AGROW>
end
if isempty(cand), msg = 'no compliant candidates yet'; return, end
xs = reshape([cand.x], 8, []).';   inw = xs(:,7) >= opt.win(1) - 0.5 & xs(:,7) <= opt.win(2) + 0.5 & xs(:,6) >= opt.win(3) & xs(:,6) <= opt.win(4);
cand = cand(inw);   if isempty(cand), msg = 'no compliant candidate in this window yet'; return, end
[~, o] = sort([cand.score]);   cand = cand(o);
lo = [-3 -3 -1 -9 -1.7 -45 65 0];   hi = [2 2 3 -1 1.7 -8 140 1500];   z = @(x) (x - lo)./(hi - lo);
use = [];
for i = 1:numel(cand)                                                   % distinct from delivered and from each other
    zi = z(cand(i).x);   okd = true;
    for q = 1:numel(M), if norm(zi - z(M(q).x)) < 0.03, okd = false; break, end, end
    for q = use, if norm(zi - z(cand(q).x)) < 0.03, okd = false; break, end, end
    if okd, use(end+1) = i; end %#ok<AGROW>
    if numel(use) >= opt.k, break, end
end
best = []; bs = Inf;
for i = use
    c = cand(i).c;   EA = E;   EA.mdl.nrev = 1;   EB = E;   EB.mdl.nrev = 2;
    SA = eval_profiles(c, EA, opt.seeds);   SB = eval_profiles(c, EB, opt.seeds);
    wm = min([SA.wmin SB.wmin]);   stalls = sum(SA.stall) + sum(SB.stall);
    hs = (mean(SA.J) + mean(SB.J))/2 + 60*(mean(SA.osc) + mean(SB.osc))/2 + 3000*stalls + 40*max(0, 60 - wm);
    if stalls == 0 && wm >= 55 && hs < bs, bs = hs;  best = struct('i',i, 'SA',SA, 'SB',SB, 'hs',hs, 'wm',wm); end
end
if isempty(best), msg = sprintf('no delivery: %d candidates tested, all stall or dip below 55 on the hold-out profiles', numel(use)); return, end
a = cand(best.i);   c = a.c;   k = numel(M) + 11;
m = struct('ISCS_Ad',c.ISCS_Ad, 'ISCS_Bd',c.ISCS_Bd, 'ISCS_Cd',c.ISCS_Cd, 'ISCS_Dd',c.ISCS_Dd, 'ISCS_Tu',c.ISCS_Tu, 'ISCS_Ty',c.ISCS_Ty);
nn = ctrl_numbers(m, 20000);   wcfa = NaN;   tmpf = fullfile(tempdir, 'deliver_tmp.mat');   save(tmpf, '-struct', 'm');
try, evalc('R = freq_analysis(tmpf, plots="none");');  wcfa = R.wc; catch, end
nm = sprintf('c%02d_du%d_w%d_th%s_ig%s_wc%s_KI%s.mat', k, round(abs(m.ISCS_Tu(2,2))), round(m.ISCS_Ty), txt(nn.th,0), txt(nn.ig,0), txt(wcfa,1), txt(nn.KI,4));
save(fullfile(out, nm), '-struct', 'm');
M(end+1) = struct('x', a.x, 'name', nm, 'cls', a.cls);   save(mf, 'M');
mdl = "A = Jeremie calibrated (Theta 0.1848, Vm 5.783e-3, kz x1.6, +1 ignition rev, scatter 3 degCA)";   if a.cls == "B", mdl = "B = Jeremie calibrated with +2 ignition revs (else as A)"; end
T = table(string(nm), string(a.cls), mdl, a.p.du, a.p.w, a.p.P, a.p.r1, a.p.r2, a.p.qw, a.p.qobs, a.p.K1, a.mu, a.wc, nn.th, nn.ig, wcfa, a.ratio, ...
          a.wmin12, a.wmin12o, mean(best.SA.J), mean(best.SB.J), mean(best.SA.osc), mean(best.SB.osc), mean(best.SA.rmse), mean(best.SB.rmse), best.wm, best.hs, string(datetime('now')), ...
          'VariableNames', {'file','design_class','design_model','du_nom','w_design','P_design','r1','r2','qw','qobs','K_I','mu','wc_design_pt','th','ig','wc_team_tool','obs_ratio', ...
          'loadstep_wmin_designmodel','loadstep_wmin_other','holdout_J_A','holdout_J_B','holdout_osc_A','holdout_osc_B','holdout_rmse_A','holdout_rmse_B','holdout_wmin','holdout_score','time'});
csv = fullfile(out, 'manifest_1207.csv');   if isfile(csv), T0 = readtable(csv, 'TextType','string'); T = [T0; T]; end   %#ok<AGROW>
writetable(T, csv);
fid = fopen(fullfile(out, 'STATUS_1207.md'), 'w');
fprintf(fid, '# Status %s\n%d of %d controllers delivered (c11...). Each one was validated on new profiles (gen_profile seeds 1001-1006) on both ignition-delay hypotheses; none stalls, minimum speed >= 55 rad/s.\nLast: %s (class %s, hold-out score %.0f).\nDetails: manifest_1207.csv\n', ...
        string(datetime('now')), numel(M), opt.target, nm, a.cls, best.hs);
fclose(fid);
msg = sprintf('DELIVERED %s class %s: holdout J %.0f/%.0f osc %.1f/%.1f rmse %.1f/%.1f wmin %.0f', nm, a.cls, mean(best.SA.J), mean(best.SB.J), mean(best.SA.osc), mean(best.SB.osc), mean(best.SA.rmse), mean(best.SB.rmse), best.wm);
end
function s = txt(x, nd)
if isnan(x), s = 'NA'; else, s = strrep(sprintf('%.*f', nd, x), '.', 'p'); end
end
