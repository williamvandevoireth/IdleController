%% plot_compare_full_runs.m  -  the three full 120 s runs on top of each other (runs 11, 13, 14)
% run 0011 = controller2, run 0013 = controller12, run 0014 = controller3 (see run_info.m).
% All three runs use the same reference profile (checked below), so speed error, throttle and ignition can be overlaid.
% Saves plots/compare_runs_11_13_14.png.

%% ---------------- settings ----------------
runs     = [11 13 14];
saveFigs = true;
tSkip    = 3;        % s, start-up transient not drawn in the error panel statistics

%% ---------------- load ----------------
here   = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'plots');
if saveFigs && ~isfolder(outDir), mkdir(outDir); end
T = run_info();
T = T(ismember(T.run, runs), :);
n = height(T);
D = cell(n,1);
for k = 1:n
    L = load(fullfile(here, T.file(k)), 'meas');  m = L.meas;
    D{k} = struct('t', m.time(:), 'om', getSig(m.omega_e), 'wr', getSig(m.omega_e_desired), ...
                  'ua', getSig(m.u_alpha), 'du', getSig(m.du_ign), 'Pl', getSig(m.P_l));
end
for k = 2:n
    L = min(numel(D{1}.wr), numel(D{k}.wr));
    if max(abs(D{1}.wr(1:L) - D{k}.wr(1:L))) > 1e-6
        warning('Runs %d and %d do not have the same reference profile.', T.run(1), T.run(k));
    end
end
lab = compose("run %d, controller%d", T.run, T.controller);
col = lines(n);   % one fixed colour per run, used in every panel

%% ---------------- figure ----------------
fig = figure('Name', 'compare full runs', 'NumberTitle', 'off', 'Position', [60 60 1100 950]);
tl  = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Test bench 2026-11-30, same reference profile');

ax(1) = nexttile(tl);  hold on;
plot(D{1}.t, D{1}.wr, 'k--', 'LineWidth', 1.4, 'DisplayName', 'reference');
for k = 1:n, plot(D{k}.t, D{k}.om, 'Color', col(k,:), 'LineWidth', 1.0, 'DisplayName', lab(k)); end
yline(50, ':r', 'stall limit', 'HandleVisibility', 'off'); grid on; ylabel('\omega_e [rad/s]'); legend('Location', 'best');

ax(2) = nexttile(tl);  hold on;
for k = 1:n, plot(D{k}.t, D{k}.om - D{k}.wr, 'Color', col(k,:), 'LineWidth', 0.8); end
grid on; ylabel('\omega_e - \omega_{ref} [rad/s]');

ax(3) = nexttile(tl);  hold on;
for k = 1:n, plot(D{k}.t, D{k}.ua, 'Color', col(k,:), 'LineWidth', 0.6); end
grid on; ylabel('u_\alpha [%]');

ax(4) = nexttile(tl);  hold on;
for k = 1:n, plot(D{k}.t, D{k}.du, 'Color', col(k,:), 'LineWidth', 0.6); end
grid on; ylabel('\Deltau_\zeta [°CA]'); xlabel('t [s]');

linkaxes(ax, 'x');  xlim(ax(1), [0 120]);
if saveFigs
    exportgraphics(fig, fullfile(outDir, 'compare_runs_11_13_14.png'), 'Resolution', 150);
end

%% ---------------- print per-run error numbers ----------------
fprintf('%-28s %10s %10s %10s\n', 'run', 'RMSE', 'MAE', 'w_min');
for k = 1:n
    w = D{k}.t >= tSkip;  e = D{k}.om(w) - D{k}.wr(w);
    fprintf('%-28s %10.2f %10.2f %10.1f\n', lab(k), sqrt(mean(e.^2)), mean(abs(e)), min(D{k}.om(w)));
end

function y = getSig(s)
    if isstruct(s) && isfield(s, 'signals'), y = s.signals.values; else, y = s; end
    y = double(y(:));
end
