%% plot_controller1.m  -  submit/controller1.mat on the calibrated model + noise
% Fig. 1: 07.12 bench profile: speed, throttle, ignition, cost J; C and D (simulated, same noise) for comparison.
% Fig. 2: speed on 4 of the unseen random profiles (gen_profile 11-14), nominal model variant.
here = fileparts(mfilename('fullpath'));   m3 = fullfile(here, '..', '..', 'M3 Controller');
addpath(fullfile(here, 'tools'), fullfile(m3, 'William', 'tools_1206'));
F = load(fullfile(here, 'data', 'calibration.mat'));
out = fullfile(here, 'figures');
m = load(fullfile(m3, 'Testbench_0712', 'ctrltest_0073.mat')).meas;   g = @(s) double(m.(s).signals.values(:));
amb = [mean(g('T_a')) mean(g('p_a')) mean(g('T_m')) mean(g('p_e'))];
pr = struct('ref', g('omega_e_desired'), 'Pl', g('u_l').*g('P_l'), 'amb', amb);
[me, ig, tq] = noisegen(pr.ref, F.nzp, 1);
C  = {load(fullfile(here, 'submit', 'controller1.mat')), load(fullfile(here, 'alternatives', 'C_c16W_bench_run0072.mat')), load(fullfile(here, 'submit', 'controller2.mat'))};
nm = {'controller1', 'C (bench J 222)', 'D = controller2 (bench J 295)'};
t = (0:numel(pr.ref)-1)'*1e-3;   R = cell(1,3);
for k = 1:3
    [S, w, u, du] = runsim(C{k}, F.par, F.G, pr, me, ig, tq);
    km = (1/(1 - F.G.kv(10)*C{k}.ISCS_Tu(2,2)^2))^2.5;
    R{k} = struct('w', w, 'u', u, 'du', du, 'J', cumsum(0.2*km*abs(w - pr.ref))*1e-3 + [0; cumsum(abs(diff(u)))], 'S', S);
    fprintf('%-30s J %.0f (tracking %.0f, throttle %.0f), min speed %.1f rad/s\n', nm{k}, S.J, S.Jt, S.Ja, S.wmin);
end

fig = figure('Name', 'controller1, 07.12 profile', 'Position', [40 40 1150 950]);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('controller1 on the calibrated model + noise, 07.12 bench profile:  J = %.0f, min speed %.1f rad/s', R{1}.S.J, R{1}.S.wmin));
yl = {'\omega_e [rad/s]', 'u_\alpha command [%]', '\Deltau_{ign} [degCA]', 'cost J'};
lw = [1.4 0.7 0.7];   col = [0 0.45 0.74; 0.93 0.69 0.13; 0.49 0.18 0.56];   ax = gobjects(1,4);
for k = 1:4
    ax(k) = nexttile; hold(ax(k), 'on'); grid(ax(k), 'on'); ylabel(ax(k), yl{k});
    if k == 1, plot(ax(k), t, pr.ref, 'k', 'DisplayName', 'reference'); end
    for c = 3:-1:1
        y = {R{c}.w, R{c}.u, R{c}.du, R{c}.J};
        plot(ax(k), t, y{k}, 'Color', col(c,:), 'LineWidth', lw(c), 'DisplayName', nm{c});
    end
end
for k = 1:4
    yy = ylim(ax(k));   on = (pr.Pl > 0).';   a = t(diff([false on]) == 1);   b = t(diff([on false]) == -1);
    for j = 1:numel(a)
        p = patch(ax(k), [a(j) b(j) b(j) a(j)], yy([1 1 2 2]), [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'EdgeColor', 'none', 'HandleVisibility', 'off');   uistack(p, 'bottom');
    end
    ylim(ax(k), yy);
end
legend(ax(1), 'Location', 'eastoutside');   legend(ax(4), 'Location', 'eastoutside');
xlabel(ax(4), 't [s]');   linkaxes(ax, 'x');
exportgraphics(fig, fullfile(out, 'controller1_0712_profile.png'), 'Resolution', 120);

fig2 = figure('Name', 'controller1, unseen profiles', 'Position', [80 80 1150 950]);
tl2 = tiledlayout(fig2, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl2, 'controller1 on unseen random profiles (calibrated model + noise)');
for s = 11:14
    P = gen_profile(s);   q = struct('ref', P.wref, 'Pl', P.Pl, 'amb', amb);   [a1, a2, a3] = noisegen(q.ref, F.nzp, 300+s);
    [S, w] = runsim(C{1}, F.par, F.G, q, a1, a2, a3);
    ax2 = nexttile; hold(ax2, 'on'); grid(ax2, 'on');
    tt = (0:numel(q.ref)-1)'*1e-3;   on = (q.Pl > 0).';   a = tt(diff([false on]) == 1);   b = tt(diff([on false]) == -1);
    for j = 1:numel(a), patch(ax2, [a(j) b(j) b(j) a(j)], [40 40 230 230], [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'EdgeColor', 'none'); end
    plot(ax2, tt, q.ref, 'k', tt, w, 'Color', col(1,:));   plot(ax2, tt, q.ref, 'k');   ylim(ax2, [40 230]);
    ylabel(ax2, '\omega_e [rad/s]');   title(ax2, sprintf('profile %d:  J = %.0f, min speed %.1f rad/s', s, S.J, S.wmin));
end
xlabel(ax2, 't [s]');
exportgraphics(fig2, fullfile(out, 'controller1_unseen_profiles.png'), 'Resolution', 120);
