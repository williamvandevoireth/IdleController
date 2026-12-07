function T = final_compare(E, idx)
%FINAL_COMPARE  All 20 controllers (c01-c10 in Controllers_1206, c11-c20 in Controllers_1207) on a second, never used set of profiles
%   (gen_profile seeds 2001..2010) under three model variants: A (+1 ignition rev, calibrated), B (+2 revs), K (+1 rev, k_zeta x2.0).
%   idx = which controllers (1..20) to run now (results are appended to final_compare_1207.mat, so it can be run in parts).
%   Columns: J, osc (rms oscillation around the 1 s mean), rmse (tracking), wmin, number of stalled profiles (of 10), per variant.
if nargin < 2, idx = 1:20; end
d1 = dir(fullfile(E.here, '..', 'controllers', 'Controllers_1206', 'c*.mat'));   d2 = dir(fullfile(E.here, '..', 'controllers', 'Controllers_1207', 'c*.mat'));
d = [d1; d2];   [~, o] = sort({d.name});   d = d(o);
mf = fullfile(E.here, 'final_compare_1207.mat');   if isfile(mf), T = load(mf).T; else, T = table(); end
seeds = 2001:2010;   var = {'A', 1, 1.6; 'B', 2, 1.6; 'K', 1, 2.0};
for i = idx
    c = load(fullfile(d(i).folder, d(i).name));   row = table(string(d(i).name), 'VariableNames', {'file'});
    for v = 1:3
        S = eval_profiles(c, E, seeds, nrev=var{v,2}, kz=var{v,3});
        row.(['J_' var{v,1}]) = mean(S.J);   row.(['osc_' var{v,1}]) = mean(S.osc);   row.(['rmse_' var{v,1}]) = mean(S.rmse);
        row.(['wmin_' var{v,1}]) = min(S.wmin);   row.(['stalls_' var{v,1}]) = sum(S.stall);
    end
    if ~isempty(T) && any(T.file == row.file(1)), T(T.file == row.file(1), :) = []; end
    T = [T; row]; %#ok<AGROW>
    save(mf, 'T');
    fprintf('%s: J %.0f/%.0f/%.0f osc %.1f/%.1f/%.1f stalls %d/%d/%d\n', d(i).name(1:3), row.J_A, row.J_B, row.J_K, row.osc_A, row.osc_B, row.osc_K, row.stalls_A, row.stalls_B, row.stalls_K);
end
end
