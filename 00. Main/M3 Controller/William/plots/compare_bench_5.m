%% compare_bench_5.m  -  the 5 controllers of the test bench (2026-11-30) simulated on our model vs the real recordings
% Each run is simulated with what the bench recorded (reference, load, ambient data, noise, initial state) and with the controller that was
% flashed (mapping of results3011/run_info.m: 0010 = 9, 0011 = 2, 0012 = 8, 0013 = 12, 0014 = 3).  Models (all use the current identification):
%   A  identified model, no structural changes (Bench_ISCS: speed sensor + ECU limits)
%   B  recommended: Bench_ISCS_Jeremie with kz x1, Vm x1, one extra ignition revolution, combustion scatter 3 degCA
%   C  Jeremie's adopted calibration: kz x1.6, Vm x0.67 (+ same delay and scatter)
% Main output: ONE figure (bench_vs_model_summary.png) comparing real vs model B for the 5 controllers: cost J, speed oscillation, stall time.
% Command window: tables of stall, cost J (tracking + throttle activity) and oscillation per segment for A, B, C.
% Set detailFigures = true for one figure per run (speed, throttle, throttle rate, ignition angle; measured vs simulated).
% "Real" J is recomputed from the recording with the same formula as the simulation (the folder holds no bench J scores).
% B and C contain random scatter: tables and the summary figure average over the seeds below.  Does not modify any model or controller file.

detailFigures = false;
here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));
addpath(fullfile(m3,'William','tools_1206'));  E = ctrl_env();  bdclose('all');
seeds = [1 2 3];
runs  = [10 11 12 13 14];  ctrlList = [9 2 8 12 3];  nm = ["c9","c2","c8","c12","c3"];     % controller numbers of results3011 (run 10: c9, 11: c2, 12: c8, 13: c12, 14: c3)

%% ---- simulations ----
RA = replay_bench(runs=runs, model="Bench_ISCS", plot=false, quiet=true);
RB = cell(numel(seeds),1);  RC = RB;
for s = 1:numel(seeds)
    RB{s} = replay_bench(runs=runs, model="Bench_ISCS_Jeremie", kz_scale=1,   vm_scale=1,    nrev_ign=1, sigma_ign=3, seed=seeds(s), plot=false, quiet=true);
    RC{s} = replay_bench(runs=runs, model="Bench_ISCS_Jeremie", kz_scale=1.6, vm_scale=0.67, nrev_ign=1, sigma_ign=3, seed=seeds(s), plot=false, quiet=true);
end

%% ---- real J from the recordings ----
res = fullfile(m3, 'TestBench_3011', 'results3011');
Jtm = zeros(5,1);  Jam = Jtm;
for i = 1:5
    cc = load(fullfile(res, sprintf('controller%d.mat', ctrlList(i))));  r = RA(i);
    kmax = 1/(1 - 2.3345e-4*cc.ISCS_Tu(2,2)^2);   ke = r.t_meas >= 15;
    Jtm(i) = trapz(r.t_meas(ke), 0.2*kmax^2.5*abs(r.w_meas(ke) - r.wref(ke)));   Jam(i) = sum(abs(diff(r.ua_meas(ke))));
end
Jm = Jtm + Jam;
seedavg = @(C, f) mean(cell2mat(cellfun(@(R) arrayfun(f, R).', C(:).', 'UniformOutput', false)), 2);
JtA = arrayfun(@(r) r.J_track, RA).';   JaA = arrayfun(@(r) r.J_act, RA).';   JA = JtA + JaA;
JtB = seedavg(RB, @(r) r.J_track);   JaB = seedavg(RB, @(r) r.J_act);   JB = JtB + JaB;
JtC = seedavg(RC, @(r) r.J_track);   JaC = seedavg(RC, @(r) r.J_act);   JC = JtC + JaC;
sB = seedavg(RB, @(r) ~isnan(r.stall_sim));   sC = seedavg(RC, @(r) ~isnan(r.stall_sim));

fprintf('\n=== stall (time in s of the first speed < 50 rad/s, "-" = none; B, C: first seed, fraction of %d seeds that stall) ===\n', numel(seeds));
fprintf('%-4s %-4s | %6s | %6s | %6s %5s | %6s %5s\n', 'run','ctrl','real','A','B','frac','C','frac');
for i = 1:5
    fprintf('%-4d %-4s | %6s | %6s | %6s %5.2f | %6s %5.2f\n', runs(i), nm(i), tt(RA(i).stall_meas), tt(RA(i).stall_sim), tt(RB{1}(i).stall_sim), sB(i), tt(RC{1}(i).stall_sim), sC(i));
end
fprintf('\n=== cost J from 15 s = tracking + throttle activity (runs 10 and 12 stalled early: not comparable) ===\n');
fprintf('%-4s %-4s | %6s %6s %6s | %6s %6s %6s | %6s %6s %6s | %6s %6s %6s\n', 'run','ctrl','real J','track','act','A J','track','act','B J','track','act','C J','track','act');
for i = 1:5
    fprintf('%-4d %-4s | %6.0f %6.0f %6.0f | %6.0f %6.0f %6.0f | %6.0f %6.0f %6.0f | %6.0f %6.0f %6.0f\n', runs(i), nm(i), Jm(i),Jtm(i),Jam(i), JA(i),JtA(i),JaA(i), JB(i),JtB(i),JaB(i), JC(i),JtC(i),JaC(i));
end
fprintf('simulated / real J: A %s | B %s | C %s   (1 = exact)\n', mat2str(round(JA./Jm,2).'), mat2str(round(JB./Jm,2).'), mat2str(round(JC./Jm,2).'));
rk = @(x) arrayfun(@(v) sum(x(:) < v) + 0.5*(sum(x(:) == v) + 1), x(:));          % ranks (ties averaged), no toolbox needed
rcorr = @(a, b) subsref(corrcoef(rk(a), rk(b)), struct('type','()','subs',{{1,2}}));
ok = [2 4 5];
fprintf('rank correlation of J with the real J, all 5 runs: A %.2f, B %.2f, C %.2f;  full profiles only (runs 11, 13, 14): A %.2f, B %.2f, C %.2f\n', ...
        rcorr(Jm,JA), rcorr(Jm,JB), rcorr(Jm,JC), rcorr(Jm(ok),JA(ok)), rcorr(Jm(ok),JB(ok)), rcorr(Jm(ok),JC(ok)));
fprintf('\n=== speed oscillation per segment: peak-to-peak [rad/s] / frequency [rad/s]: real | A | B | C (B, C averaged over seeds) ===\n');
p2pReal = nan(5,1);  p2pB = p2pReal;  p2pA = p2pReal;
for i = 1:5
    S = RA(i).seg;
    for sg = 1:height(S)
        if isnan(S.p2p_meas(sg)) && isnan(S.p2p_sim(sg)), continue, end
        pb = mean(cellfun(@(R) R(i).seg.p2p_sim(sg), RB), 'omitnan');   fb = mean(cellfun(@(R) R(i).seg.f_sim(sg), RB), 'omitnan');
        pc = mean(cellfun(@(R) R(i).seg.p2p_sim(sg), RC), 'omitnan');   fc = mean(cellfun(@(R) R(i).seg.f_sim(sg), RC), 'omitnan');
        fprintf('%-4s %-16s | real %5.0f / %4.1f | A %5.0f / %4.1f | B %5.0f / %4.1f | C %5.0f / %4.1f\n', nm(i), S.segment(sg), S.p2p_meas(sg), S.f_meas(sg), S.p2p_sim(sg), S.f_sim(sg), pb, fb, pc, fc);
        if sg == 1, p2pReal(i) = S.p2p_meas(sg);  p2pA(i) = S.p2p_sim(sg);  p2pB(i) = pb; end     % segment 1 = 105 rad/s, no load (all 5 runs)
    end
end

%% ---- one summary figure: real vs recommended model B ----
blue = [0 0.45 0.74];  red = [0.85 0.33 0.1];
lab = categorical(cellstr(nm), cellstr(nm));
f = figure('Color','w','Position',[80 80 1350 440]);
tl = tiledlayout(f, 1, 3, 'TileSpacing','compact', 'Padding','compact');
title(tl, 'Test bench 30.11: 5 controllers, real recording vs simulation (recommended model)', 'FontWeight','bold');

nexttile; b = bar(lab, [Jm JB], 'grouped'); b(1).FaceColor = blue;  b(2).FaceColor = red;  set(gca, 'YScale','log'); grid on
ylabel('cost J (log axis)'); title('Cost J');  legend({'real','model'}, 'Location','northwest');
text(1:5, max([Jm JB],[],2)*1.25, {'stalled early','','stalled early','',''}, 'HorizontalAlignment','center', 'FontSize',8, 'Color',[0.4 0.4 0.4]);
ylim([10 max([Jm;JB])*3]);

nexttile; b = bar(lab, [p2pReal p2pB], 'grouped'); b(1).FaceColor = blue;  b(2).FaceColor = red;  grid on
ylabel('peak-to-peak speed [rad/s]'); title('Speed oscillation at 105 rad/s, no load');

nexttile; st = [cellfun(@(r) r, {RA.stall_meas}).' cellfun(@(r) r, {RB{1}.stall_sim}).'];
v = st;  v(isnan(v)) = 0;   b = bar(lab, v, 'grouped'); b(1).FaceColor = blue;  b(2).FaceColor = red;  grid on
ylabel('time of stall [s]'); title('Engine stall (speed < 50 rad/s)');  ylim([0 25]);
for j = 1:2, for i = 1:5, if isnan(st(i,j)), text(b(j).XEndPoints(i), 0.8, 'none', 'Rotation',90, 'HorizontalAlignment','left', 'FontSize',9, 'Color',[0.3 0.3 0.3]); end, end, end
out = fullfile(here, 'bench_vs_model_summary.png');   exportgraphics(f, out, 'Resolution', 150);   fprintf('\nsaved %s\n', out);

%% ---- optional: one detailed figure per run (four signals of Controllervergleich_0013_0014.png) ----
if detailFigures
    grey = [0.65 0.65 0.65];
    rate = @(t, u) gradient(movmean(u(:), 100), t(:));        % throttle rate [%/s], 0.1 s smoothing (1 ms samples)
    for i = 1:5
        r = RA(i);  rb = RB{1}(i);
        g = figure('Color','w','Position',[60 60 1250 900]);
        tl = tiledlayout(g, 4, 1, 'TileSpacing','compact', 'Padding','compact');
        title(tl, sprintf('Run %d, controller %s: real J %.0f, model A %.0f, model B %.0f (seed 1: %.0f); stall real %s, A %s, B %s', ...
              runs(i), nm(i), Jm(i), JA(i), JB(i), rb.J, tt(r.stall_meas), tt(r.stall_sim), tt(rb.stall_sim)));
        nexttile; plot(r.t_meas, r.wref, 'k--', 'DisplayName','reference'); hold on
        plot(r.t_meas, r.w_meas, 'Color',blue, 'LineWidth',1.1, 'DisplayName','measured');
        plot(r.t_sim, r.w_sim, 'Color',grey, 'DisplayName','A');   plot(rb.t_sim, rb.w_sim, 'Color',red, 'DisplayName','B');
        grid on; ylabel('speed [rad/s]'); ylim([0 220]); legend('Location','eastoutside'); title('Speed vs reference');
        nexttile; plot(r.t_meas, r.ua_meas, 'Color',blue, 'LineWidth',1.1); hold on; plot(r.t_sim, r.ua_sim, 'Color',grey); plot(rb.t_sim, rb.ua_sim, 'Color',red);
        grid on; ylabel('throttle [%]'); title('Throttle position (measured) / throttle (simulated)');
        nexttile; plot(r.t_meas, rate(r.t_meas, r.ua_meas), 'Color',blue); hold on; plot(r.t_sim, rate(r.t_sim, r.ua_sim), 'Color',grey); plot(rb.t_sim, rate(rb.t_sim, rb.ua_sim), 'Color',red);
        grid on; ylabel('d(throttle)/dt [%/s]'); title('Throttle rate (0.1 s smoothing)');
        nexttile; plot(r.t_meas, r.du_meas, 'Color',blue, 'LineWidth',1.1); hold on; plot(r.t_sim, r.du_sim, 'Color',grey); plot(rb.t_sim, rb.du_sim, 'Color',red);
        grid on; ylabel('ignition [degCA]'); ylim([-60 5]); xlabel('t [s]'); title('Ignition angle (limits 0 and -50 degCA)');
        out = fullfile(here, sprintf('bench_vs_model_run%d_%s.png', runs(i), nm(i)));   exportgraphics(g, out, 'Resolution', 130);   fprintf('saved %s\n', out);
    end
end

function s = tt(x)
if isnan(x), s = '-'; else, s = sprintf('%.1f', x); end
end
