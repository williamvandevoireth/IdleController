%% plot_engine_vs_noise_0712.m  -  controllers A-E (runs 0070-0074): real engine vs calibrated model + noise
% One figure, 3 tiles above each other: (1) engine speed, (2) simulated speed (calibrated + noise, same
% reference/load/ambient as each run, same seeds as compare_model_engine_0712.m), (3) difference sim - engine.
here = fileparts(mfilename('fullpath'));   m3 = fullfile(here, '..', '..', 'M3 Controller');
addpath(fullfile(here, 'tools'));
bd = fullfile(m3, 'Testbench_0712');   out = fullfile(here, 'figures', 'bench_0712');   if ~isfolder(out), mkdir(out); end
F = load(fullfile(here, 'data', 'calibration.mat'));
f = dir(fullfile(bd, '*_c*.mat'));   [~,o] = sort({f.name});   f = f(o);
R = cell(1,5);   names = strings(1,5);
for i = 1:5
    m = load(fullfile(bd, sprintf('ctrltest_%04d.mat', 69+i))).meas;
    g = @(s) double(m.(s).signals.values(:));
    c = load(fullfile(bd, f(i).name));   names(i) = extractBefore(f(i).name, '_du');
    pr = struct('ref', g('omega_e_desired'), 'Pl', g('u_l').*g('P_l'), 'amb', [mean(g('T_a')) mean(g('p_a')) mean(g('T_m')) mean(g('p_e'))]);
    [me, ig, tq] = noisegen(pr.ref, F.nzp, 41+i);
    [~, ws] = runsim(c, F.par, F.G, pr, me, ig, tq);
    we = g('omega_e');   n = min(numel(we), numel(ws));
    R{i} = struct('t', m.omega_e.time(1:n), 'ref', pr.ref(1:n), 'we', we(1:n), 'ws', ws(1:n), 'load', pr.Pl(1:n) > 0);
    fprintf('%04d %-12s  RMS(sim-engine) %5.2f rad/s, mean %+5.2f, max |diff| %5.1f\n', 69+i, names(i), ...
            rms(R{i}.ws - R{i}.we), mean(R{i}.ws - R{i}.we), max(abs(R{i}.ws - R{i}.we)));
end

fig = figure('Name', 'engine vs calibrated+noise', 'Position', [60 60 1100 950]);
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Controllers A-E, bench 07.12: real engine vs calibrated model + noise');
yl  = {'\omega_e engine [rad/s]', '\omega_e model+noise [rad/s]', '\omega_{model} - \omega_{engine} [rad/s]'};
lim = [50 200; 50 200; -60 60];
col = lines(5);   ax = gobjects(1,3);
for k = 1:3
    ax(k) = nexttile; hold(ax(k), 'on'); grid(ax(k), 'on'); ylabel(ax(k), yl{k}); ylim(ax(k), lim(k,:));
    t = R{1}.t;   on = R{1}.load.';   a = t(diff([false on]) == 1);   b = t(diff([on false]) == -1);
    for j = 1:numel(a)
        patch(ax(k), [a(j) b(j) b(j) a(j)], lim(k,[1 1 2 2]), [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    end
    if k < 3, plot(ax(k), t, R{1}.ref, 'k', 'DisplayName', 'reference'); else, yline(ax(k), 0, 'k', 'HandleVisibility', 'off'); end
    for i = 1:5
        y = {R{i}.we, R{i}.ws, R{i}.ws - R{i}.we};
        plot(ax(k), R{i}.t, y{k}, 'Color', col(i,:), 'DisplayName', names(i));
    end
end
legend(ax(1), 'Interpreter', 'none', 'Location', 'eastoutside');
legend(ax(2), 'Interpreter', 'none', 'Location', 'eastoutside');
legend(ax(3), names, 'Interpreter', 'none', 'Location', 'eastoutside');
xlabel(ax(3), 't [s]');   linkaxes(ax, 'x');
exportgraphics(fig, fullfile(out, 'engine_vs_noise_model_diff.png'), 'Resolution', 130);
fprintf('Saved %s\n', fullfile(out, 'engine_vs_noise_model_diff.png'));
