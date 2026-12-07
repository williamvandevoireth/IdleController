%% plot_bench_0712.m  -  test bench session 07.12, runs 0070-0074 = controllers A-E (measured data only)
% One window per controller + one comparison window. PNGs go to figures/bench_0712/. Grey areas = load on.
here = fileparts(mfilename('fullpath'));
bd   = fullfile(here, '..', '..', 'M3 Controller', 'Testbench_0712');
out  = fullfile(here, 'figures', 'bench_0712');   if ~isfolder(out), mkdir(out); end
f = dir(fullfile(bd, '*_c*.mat'));   [~,o] = sort({f.name});   f = f(o);
D = cell(1,5);
for i = 1:5
    m = load(fullfile(bd, sprintf('ctrltest_%04d.mat', 69+i))).meas;
    g = @(s) double(m.(s).signals.values(:));
    c = load(fullfile(bd, f(i).name));
    d = struct();
    d.t = m.omega_e.time(:);   n = numel(d.t);
    d.w = g('omega_e');   d.ref = g('omega_e_desired');   d.du = g('du_ign');   d.ua = g('u_alpha');
    d.cmd = g('cont_out');   d.cmd(end+1:n) = d.cmd(end);   d.pm = g('p_m')/1000;   d.load = g('u_l') > 0.5;
    d.name = extractBefore(f(i).name, '_du');
    km = (1/(1 - 2.3345e-4*c.ISCS_Tu(2,2)^2))^2.5;
    d.Jt = cumsum(0.2*km*abs(d.w - d.ref))*1e-3;   d.Ja = [0; cumsum(abs(diff(d.cmd)))];   d.J = d.Jt + d.Ja;
    D{i} = d;
end

for i = 1:5
    d = D{i};
    fig = figure('Name', d.name, 'Position', [40+30*i 40 1100 950]);
    tl = tiledlayout(fig, 6, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('Run %04d, %s:  J = %.0f (tracking %.0f + throttle %.0f), min speed %.1f rad/s', ...
          69+i, d.name, d.J(end), d.Jt(end), d.Ja(end), min(d.w)), 'Interpreter', 'none');
    ax = gobjects(1,6);
    ax(1) = nexttile; plot(d.t, d.ref, 'k', d.t, d.w); ylabel('\omega_e [rad/s]'); legend('reference', 'measured', 'AutoUpdate', 'off');
    ax(2) = nexttile; plot(d.t, d.w - d.ref); ylabel('error [rad/s]');
    ax(3) = nexttile; plot(d.t, d.ua, d.t, d.cmd); ylabel('u_\alpha [%]'); legend('measured', 'command', 'AutoUpdate', 'off');
    ax(4) = nexttile; plot(d.t, d.du); ylabel('\Deltau_{ign} [degCA]');
    ax(5) = nexttile; plot(d.t, d.pm); ylabel('p_m [kPa]');
    ax(6) = nexttile; plot(d.t, d.Jt, d.t, d.Ja, d.t, d.J); ylabel('cost J'); xlabel('t [s]'); legend('tracking', 'throttle', 'total', 'Location', 'northwest', 'AutoUpdate', 'off');
    for k = 1:6, shade(ax(k), d.t, d.load); grid(ax(k), 'on'); end
    linkaxes(ax, 'x');
    exportgraphics(fig, fullfile(out, sprintf('run%04d_%s.png', 69+i, d.name)), 'Resolution', 130);
end

fig = figure('Name', 'comparison A-E', 'Position', [60 60 1200 950]);
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');   title(tl, 'All five controllers');
ax = gobjects(1,4);   yl = {'\omega_e [rad/s]', 'u_\alpha command [%]', '\Deltau_{ign} [degCA]', 'cost J'};
for k = 1:4, ax(k) = nexttile; hold(ax(k), 'on'); grid(ax(k), 'on'); ylabel(ax(k), yl{k}); end
plot(ax(1), D{1}.t, D{1}.ref, 'k', 'DisplayName', 'reference');
col = lines(5);
for i = 1:5
    d = D{i};   y = {d.w, d.cmd, d.du, d.J};
    for k = 1:4, plot(ax(k), d.t, y{k}, 'Color', col(i,:), 'DisplayName', d.name); end
end
legend(ax(1), 'Interpreter', 'none', 'Location', 'eastoutside', 'AutoUpdate', 'off');
legend(ax(4), 'Interpreter', 'none', 'Location', 'eastoutside', 'AutoUpdate', 'off');
for k = 1:4, shade(ax(k), D{1}.t, D{1}.load); end
xlabel(ax(4), 't [s]');   linkaxes(ax, 'x');
exportgraphics(fig, fullfile(out, 'comparison_A_to_E.png'), 'Resolution', 130);
fprintf('Figures saved in %s\n', out);

function shade(ax, t, on)
% grey background while the load is on
on = on(:).';   a = t(diff([false on]) == 1);   b = t(diff([on false]) == -1);
yl = ylim(ax);   hold(ax, 'on');
for j = 1:numel(a)
    p = patch(ax, [a(j) b(j) b(j) a(j)], yl([1 1 2 2]), [0.5 0.5 0.5], 'FaceAlpha', 0.15, 'EdgeColor', 'none', 'HandleVisibility', 'off');
    uistack(p, 'bottom');
end
ylim(ax, yl);
end
