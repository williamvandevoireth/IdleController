function sweep_cal4(cfg, seeds, tol)
%SWEEP_CAL4  step 2h: closed-loop check (5 runs of 30.11, first 30 s) of calibrations, with a score that respects the
%   repeatability of the bench itself.
%   Measured on the recordings (06.12): the same condition (105 rad/s, no load) measured twice in the same run, 20 s apart,
%   gives peak-to-peak amplitudes that differ by |log| = 0.14 (G), 0.20 (c2), 0.26 (L12); the two halves of the load segment
%   by up to 0.48. A model cannot be expected to do better than the bench repeats itself.
%   score_old  = mean |log(p2p_sim/p2p_meas)| + 0.5 per wrong stall            (as in sweep_cal3)
%   score_tol  = mean max(0, |log(p2p_sim/p2p_meas)| - tol) + 0.5 per wrong stall  (0 = every segment within bench repeatability)
%   Each configuration is simulated with every seed of the combustion scatter: the spread shows the model's own randomness.
% cfg rows: [kz_scale vm_scale nrev_ign sigma_ign theta_scale]
if nargin < 1 || isempty(cfg)
    cfg = [ 1.6 0.67 1    3 1        % adopted on 06.12 (k_zeta x1.6 fits the oscillations, NOT the static means)
            1   0.67 1    3 0.62     % hypothesis: lower inertia, k_zeta as given (fits the static means of 30.11)
            1   1    1    3 0.62
            1.2 0.67 1    3 0.75
            1   0.67 0.75 3 0.62 ];
end
if nargin < 2 || isempty(seeds), seeds = [1 2 3]; end
if nargin < 3 || isempty(tol), tol = 0.2; end
runs = [10 11 12 13 14];   nm = ["L9","c2","F","L12","G"];
Rm = replay_bench(runs=runs, model="Bench_ISCS", plot=false, quiet=true, T_cap=30);
fprintf('\n%-30s %-5s %10s %10s', 'kz  Vm  nrev  sigma  theta', 'seed', 'score_old', 'score_tol');
for k = 1:5, fprintf('| %-25s', nm(k)); end;   fprintf('\n');
fprintf('%-30s %-5s %10s %10s', 'MEASURED', '', '', '');
for k = 1:5, fprintf('| %s', cellLine(Rm(k).stall_meas, Rm(k).seg.p2p_meas(1:2), Rm(k).seg.f_meas(1:2))); end;   fprintf('\n');
[so0, st0] = score(Rm, Rm, tol);                    % the group's model (Bench_ISCS, identified parameters, no calibration)
fprintf('%-30s %-5s %10.2f %10.2f', 'OLD MODEL (Bench_ISCS)', '', so0, st0);
for k = 1:5, fprintf('| %s', cellLine(Rm(k).stall_sim, Rm(k).seg.p2p_sim(1:2), Rm(k).seg.f_sim(1:2))); end;   fprintf('\n');
summary = zeros(size(cfg,1), 4);
for i = 1:size(cfg,1)
    so = zeros(numel(seeds),1);   st = so;
    for j = 1:numel(seeds)
        R = replay_bench(runs=runs, model="Bench_ISCS_Jeremie", plot=false, quiet=true, T_cap=30, kz_scale=cfg(i,1), ...
                         vm_scale=cfg(i,2), nrev_ign=cfg(i,3), sigma_ign=cfg(i,4), theta_scale=cfg(i,5), seed=seeds(j));
        [so(j), st(j)] = score(Rm, R, tol);
        fprintf('%-30s %-5d %10.2f %10.2f', sprintf('%-4g %-4g %-5g %-6g %-5g', cfg(i,:)), seeds(j), so(j), st(j));
        for k = 1:5, fprintf('| %s', cellLine(R(k).stall_sim, R(k).seg.p2p_sim(1:2), R(k).seg.f_sim(1:2))); end
        fprintf('\n');
    end
    summary(i,:) = [mean(so) std(so) mean(st) std(st)];
end
fprintf('cell = stall time (-- = none) | p2p no load / p2p load [rad/s] | frequency no load / load [rad/s]\n\n');
fprintf('SUMMARY over seeds (mean +- std):\n');
for i = 1:size(cfg,1)
    fprintf('  %-30s score_old %.2f +- %.2f   score_tol %.2f +- %.2f\n', sprintf('%-4g %-4g %-5g %-6g %-5g', cfg(i,:)), summary(i,:));
end
end

function [so, st] = score(Rm, R, tol)
e = [];   et = [];
for k = 1:numel(R)
    sm = ~isnan(Rm(k).stall_meas);   ss = ~isnan(R(k).stall_sim);
    e(end+1) = 0.5*(sm ~= ss);   et(end+1) = e(end); %#ok<AGROW>
    for s = 1:2
        a = Rm(k).seg.p2p_meas(s);   b = R(k).seg.p2p_sim(s);
        if ~isnan(a) && ~isnan(b) && a > 0 && b > 0
            e(end+1) = abs(log(b/a));   et(end+1) = max(0, e(end) - tol); %#ok<AGROW>
        end
    end
end
so = mean(e);   st = mean(et);
end

function s = cellLine(ts, a, f)
if isnan(ts), st = '  --'; else, st = sprintf('%4.1f', ts); end
s = sprintf('%-25s', sprintf('%s %3.0f/%3.0f %4.1f/%4.1f ', st, a(1), a(2), f(1), f(2)));
end
