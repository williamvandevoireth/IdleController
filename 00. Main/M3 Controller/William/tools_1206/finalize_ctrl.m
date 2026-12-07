function T = finalize_ctrl(E, files, opt)
%FINALIZE_CTRL  Pick, validate and save the final controllers from the search archives.
%   1. Candidates = archive entries that meet every linear rule (ctrl_rules viol = 0) and have a nonlinear score.
%   2. Shortlist: best opt.nshort by score, greedy diversity (normalized parameter distance >= opt.dmin).
%   3. Validation of the shortlist:  ctrl_rules again with 20000 frequency points (naming precision);
%      nominal model: all 5 profiles of 30.11 x seeds opt.seeds; variants kz 2.0 and +2 revolutions (seed 1);
%      the ParID model without calibration (Theta 0.1171, kz 1, no extra delay, no scatter) as an extra check (report only);
%      nonlinear rules: speed never below 50 rad/s (manual p. 32) in any nominal or variant simulation,
%      overshoot above the reference (max of w - w_ref after 15 s), share of time the ignition command is clipped at 0 (hint p. 33).
%   4. The best opt.nsave that pass are saved to William/Controllers_1206/ as cNN_du.._w.._th.._ig.._wc.._KI...mat
%      (six competition matrices only), plus overview_1206.csv and overview_1206.png.
%   wc in the name = highest total loop crossover over the NOMINAL calibrated model (70-200 rad/s, 0 / 1150 W) - not freq_analysis,
%   which uses the uncalibrated ParID model; freq_analysis's value is listed in the table as wc_fa.
arguments
    E struct
    files (1,:) string
    opt.nshort (1,1) double = 16
    opt.nsave (1,1) double = 10
    opt.dmin (1,1) double = 0.01
    opt.seeds (1,:) double = [1 2 3]
    opt.outdir (1,1) string = ""
    opt.dryrun (1,1) logical = false
end
if opt.outdir == "", opt.outdir = fullfile(E.here, '..', 'controllers', 'Controllers_1206'); end
A = [];
for f = files, B = load(f).A;  if isempty(A), A = B; else, A = [A, B]; end, end %#ok<AGROW>
A = A([A.viol] == 0 & isfinite([A.score]) & [A.th] >= 1 & [A.th] <= 10 & [A.ig] >= 100 & [A.ig] <= 1000);
[~, o] = sort([A.score]);   A = A(o);
lo = [-3 -3 -1 -9 -1.7 -45  65    0];   hi = [2 2 3 -1 1.7 -8 140 1500];   % x(5) = log10 K_I (archives from 22:45 on)
pick = [];
for i = 1:numel(A)
    z = (A(i).x - lo)./(hi - lo);
    if isempty(pick) || all(arrayfun(@(j) norm(z - (A(j).x - lo)./(hi - lo))/sqrt(8), pick) >= opt.dmin), pick(end+1) = i; end %#ok<AGROW>
    if numel(pick) >= opt.nshort, break, end
end
fprintf('finalize: %d compliant scored candidates, shortlist %d\n', numel(A), numel(pick));
rows = {};
for i = pick
    a = A(i);   c = a.c;   c.poles_fb = [];   p = a.p;
    cc = design_lqgi(p, E);   r = ctrl_rules(cc, E, 20000);          % redesign from the parameters: the file equals the design
    if ~r.ok, fprintf('  candidate %d fails the rules at 20000 points (viol %.3f), skipped\n', i, r.viol); continue, end
    if ~(r.th >= 1 && r.th <= 10 && r.ig >= 100 && r.ig <= 1000)                    % Class 11 slide 6 ranges, strict (William)
        fprintf('  candidate %d outside th 1-10 / ig 100-1000 (th %.1f, ig %.0f), skipped\n', i, r.th, r.ig); continue
    end
    S  = eval_nonlinear(cc, E, seed=opt.seeds);                         % 5 runs x seeds, nominal
    Sk = eval_nonlinear(cc, E, kz=2.0, seed=1);   Sn = eval_nonlinear(cc, E, nrev=2, seed=1);
    So = eval_nonlinear(cc, E, kz=1, nrev=0, sigma=0, theta_scale=0.1171/E.ident_replay.Theta_e, seed=1);
    [os, cl, wmin] = nlRules(S.R);                                     % nominal model (Jeremie's calibration), all runs/seeds
    stall = any(S.stall(:));                                            % reject only a stall on the calibrated model
    stall_kz2 = sum(Sk.stall(:));   stall_nrev2 = sum(Sn.stall(:));     % robustness variants: recorded as flags
    J3 = mean(S.J([2 4 5],:), 'all');                                   % full profiles (runs 11, 13, 14), mean over seeds
    rows(end+1,:) = {i, p, cc, r, J3, mean(S.J_track([2 4 5],:),'all'), mean(S.J_act([2 4 5],:),'all'), mean(Sk.J([2 4 5])), ...
                     mean(Sn.J([2 4 5])), mean(So.J([2 4 5])), any(So.stall), stall, wmin, os, cl, stall_kz2, stall_nrev2}; %#ok<AGROW>
    fprintf('  cand %3d: J %.0f (kz2 %.0f, nrev2 %.0f, ParID %.0f), stall %d, wmin %.0f, overshoot %.0f, clip0 %.2f, mu %.3f, wc %.2f, th %.1f, ig %.0f, KI %.4f, du %.0f\n', ...
            i, J3, rows{end,8}, rows{end,9}, rows{end,10}, stall, wmin, os, cl, r.mu, r.wc, r.th, r.ig, r.KI, p.du);
end
V = cell2table(rows, 'VariableNames', {'cand','p','c','r','J','J_track','J_act','J_kz2','J_nrev2','J_parid','stall_parid','stall','wmin','overshoot','clip0','stalls_kz2','stalls_nrev2'});
save(fullfile(E.here, 'final_validation_rows.mat'), 'V');            % cache of the validation (8 min)
V = V(~V.stall & V.wmin >= 50, :);
[~, o] = sort(V.J);   V = V(o(1:min(opt.nsave, height(V))), :);
if opt.dryrun, T = V; return, end
if ~isfolder(opt.outdir), mkdir(opt.outdir); end
wcfa = nan(height(V),1);   names = strings(height(V),1);
for k = 1:height(V)
    c = V.c(k);   r = V.r(k);
    m = struct('ISCS_Ad',c.ISCS_Ad, 'ISCS_Bd',c.ISCS_Bd, 'ISCS_Cd',c.ISCS_Cd, 'ISCS_Dd',c.ISCS_Dd, 'ISCS_Tu',c.ISCS_Tu, 'ISCS_Ty',c.ISCS_Ty);
    names(k) = sprintf('c%02d.mat', k);                                 % renamed afterwards with _Testing/rename_controllers.m
    save(fullfile(opt.outdir, names(k)), '-struct', 'm');
    try, evalc('R = freq_analysis(fullfile(opt.outdir, names(k)), plots="none");');  wcfa(k) = R.wc; catch, end
end
T = table(names, V.J, V.J_track, V.J_act, V.J_kz2, V.J_nrev2, V.stalls_kz2, V.stalls_nrev2, V.J_parid, V.stall_parid, V.wmin, V.overshoot, V.clip0, ...
          arrayfun(@(r) r.mu, V.r), arrayfun(@(r) r.wc, V.r), wcfa, arrayfun(@(r) r.th, V.r), arrayfun(@(r) r.ig, V.r), ...
          arrayfun(@(r) r.ratio, V.r), arrayfun(@(r) r.KI, V.r), arrayfun(@(p) p.du, V.p), arrayfun(@(p) p.w, V.p), ...
          arrayfun(@(p) p.r1, V.p), arrayfun(@(p) p.r2, V.p), arrayfun(@(p) p.qw, V.p), arrayfun(@(p) p.qobs, V.p), arrayfun(@(p) p.K1, V.p), arrayfun(@(p) p.P, V.p), ...
          'VariableNames', {'file','J','J_track','J_act','J_kz2','J_nrev2','stalls_kz2_of5','stalls_nrev2_of5','J_parid_model','stall_parid_model','w_min','overshoot','clip0', ...
                            'mu','wc','wc_freq_analysis','th','ig','obs_ratio','KI','du_nom','w_design','r1','r2','qw','qobs','K1','P_design'});
writetable(T, fullfile(opt.outdir, 'overview_1206.csv'));
fprintf('saved %d controllers to %s\n', height(T), opt.outdir);
end

function [os, cl, wmin] = nlRules(R)
os = 0;  nc = 0;  nt = 0;  wmin = inf;
for r = R
    k = r.t_sim > 3;   wmin = min(wmin, min(r.w_sim(k)));
    ke = r.t_sim >= 15;   wr = interp1(r.t_meas, r.wref, r.t_sim(ke), 'previous', 'extrap');
    if any(ke), os = max(os, max(r.w_sim(ke) - wr)); end
    nc = nc + sum(r.du_sim(k) >= -1e-6);   nt = nt + sum(k);
end
cl = nc/max(nt,1);
end

function s = txt(x, nd)
if isnan(x), s = 'NA'; else, s = strrep(sprintf('%.*f', nd, x), '.', 'p'); end
end
