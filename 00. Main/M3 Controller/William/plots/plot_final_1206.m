%% plot_final_1206.m  -  summary figures of the 10 controllers in William/Controllers_1206 (06.12.2026), in the style of our earlier plots
% Output folder Controllers_1206/figures/:
%   00_table.png                     key values of every controller
%   01_freq_controller_Bode.png      Bode of all controllers overlaid (freq_analysis, plots="controller": same figure as TestBench_3011/freq_figures)
%   ta_style_cNN.png                 per controller, as plot_ta_style_cal.m: |C| speed error -> throttle / ignition, loop gain of each path,
%                                    crossovers written on the plot; design point (ISCS_Ty, ISCS_Tu(2,2), no load)
%   stability_cNN.png                per controller, as stability_*.png: Nyquist per operating point + mu bars (red/yellow/green)
%   run0013_cNN.png                  per controller, as results3011/plots/run0013_ctrl12.png: simulated run on the profile of the last
%                                    bench session (30.11, run 13), four panels: speed vs reference, throttle, ignition, load
%   run0013_all.png                  speed of all 10 controllers on that profile, with the measured bench run of c12
% Model everywhere = Jeremie's calibrated model (Theta 0.1848, k_zeta x1.6, +1 ignition revolution, bench speed sensor, 1-sample delay;
% simulation with combustion scatter 3 degCA, seed 1). Values recomputed from the controller files. About 2 minutes.

here = fileparts(mfilename('fullpath'));  addpath(here, fullfile(here,'..','tools_1206'));
E = ctrl_env();  bdclose('all');
here = fileparts(which('plot_final_1206'));  out = fullfile(here, '..', 'controllers', 'Controllers_1206');  fig = fullfile(out, 'figures');
if ~isfolder(fig), mkdir(fig); end
d = dir(fullfile(out, 'c*.mat'));  [~, o] = sort({d.name});  d = d(o);  n = numel(d);
OV = readtable(fullfile(out, 'overview_1206.csv'), 'TextType', 'string');
files = string(fullfile(out, {d.name}));
C = cell(n,1);  Rr = cell(n,1);  lab = strings(n,1);
for i = 1:n, C{i} = load(files(i));  Rr{i} = ctrl_rules(C{i}, E, 20000);  lab(i) = extractBefore(string(d(i).name), "_"); end
blue = [0 0.447 0.741];  red = [0.85 0.325 0.098];  yel = [0.929 0.694 0.125];  grn = [0.466 0.674 0.188];
mdl = 'Jeremie''s calibrated model (\Theta 0.1848, k_\zeta x1.6, +1 rev. ign. delay)';

%% ---------------- 00 table ----------------
cols = {'Controller','\Delta u_{\zeta,nom} [°CA]','\omega_{nom} [rad/s]','K_I','J model','J track','J throttle','\mu','w_c [rad/s]', ...
        'w_c freq\_analysis','th [rad/s]','ig [rad/s]','obs. ratio','min \omega [rad/s]','stalls +2 rev'};
f = figure('Color','w','Position',[40 40 1500 560]);  ax = axes(f,'Position',[0 0 1 1]);  axis(ax,'off');  hold(ax,'on');  xlim(ax,[0 1]);  ylim(ax,[0 1]);  ax.XLimMode = 'manual';  ax.YLimMode = 'manual';
xw = [0.06 0.085 0.07 0.04 0.05 0.05 0.06 0.04 0.06 0.08 0.055 0.055 0.06 0.07 0.07];  xw = xw/sum(xw)*0.96;  x0 = 0.02 + [0 cumsum(xw(1:end-1))];
y0 = 0.80;  dy = 0.064;
text(ax, 0.02, 0.95, ['Controllers of 06.12.2026 (William/Controllers\_1206) on ' mdl], 'FontWeight','bold', 'FontSize',12);
for j = 1:numel(cols), text(ax, x0(j), y0+0.065, cols{j}, 'FontWeight','bold', 'FontSize',9); end
for i = 1:n
    k = find(contains(OV.file, lab(i) + "_"), 1);   c = C{i};   r = Rr{i};
    v = {char(lab(i)), sprintf('%.0f',c.ISCS_Tu(2,2)), sprintf('%.0f',c.ISCS_Ty), sprintf('%.0f',OV.K1(k)), sprintf('%.0f',OV.J(k)), ...
         sprintf('%.0f',OV.J_track(k)), sprintf('%.0f',OV.J_act(k)), sprintf('%.2f',r.mu), sprintf('%.1f',r.wc), sprintf('%.1f',OV.wc_freq_analysis(k)), ...
         sprintf('%.1f',r.th), sprintf('%.0f',r.ig), sprintf('%.1f',OV.obs_ratio(k)), sprintf('%.0f',OV.w_min(k)), sprintf('%d of 5',OV.stalls_nrev2_of5(k))};
    if mod(i,2) == 0, rectangle(ax,'Position',[0.015 y0-(i-1)*dy-0.03 0.97 dy],'FaceColor',[0.95 0.95 0.95],'EdgeColor','none'); end
    for j = 1:numel(v), text(ax, x0(j), y0-(i-1)*dy, v{j}, 'FontSize',10, 'Interpreter','none'); end
end
text(ax, 0.02, 0.07, ['Requirements (manual p. 32-36, exercise classes 8/10/11): \mu \geq 0.5 and w_c \leq 4 rad/s at the design point; th \approx 1-10 and ' ...
     'ig \approx 100-1000 rad/s (controller alone, normalized); observer \approx 3x faster (ratio 2-4); speed never below 50 rad/s.'], 'FontSize',9);
text(ax, 0.02, 0.03, ['J model = mean of runs 11/13/14 x 3 seeds (the model underestimates the bench J).  w_c freq\_analysis = worst over 70-200 rad/s on the ' ...
     'uncalibrated ParID model (used in the file names).  stalls +2 rev = variant with one more ignition revolution of delay.'], 'FontSize',9);
exportgraphics(f, fullfile(fig, '00_table.png'), 'Resolution', 150);  close(f);

%% ---------------- 01 Bode of all controllers (team tool) ----------------
evalc('freq_analysis(cellstr(files), plots="controller", export=string(fig));');
fb = dir(fullfile(fig, '*.png'));  fb = fb(~startsWith({fb.name}, {'00_','01_','ta_','stab','run'}));
for i = 1:numel(fb), movefile(fullfile(fig, fb(i).name), fullfile(fig, ['01_' fb(i).name])); end
close all

%% ---------------- per controller: TA style + stability ----------------
w = logspace(-1, 2.5, 2500);   wn = logspace(-2, log10(0.999*pi/E.Ts), 4000);
ops = [70 0; 70 1150; 100 0; 100 1150; 140 0; 140 1150; 200 0; 200 1150];
for i = 1:n
    c = C{i};   ws = round(c.ISCS_Ty);   du = c.ISCS_Tu(2,2);
    [G, Cp] = loopParts(c, E, ws, 0, w);
    Lth = G(1,:).*Cp(1,:);   Lig = G(2,:).*Cp(2,:);
    wth = lastCross(w, Lth);   wig = lastCross(w, Lig);   wCth = lastCross(w, Cp(1,:));   wCig = lastCross(w, Cp(2,:));
    f = figure('Color','w','Position',[50 50 1600 1080]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing','compact', 'Padding','compact');
    title(tl, {sprintf('%s on %s', lab(i), mdl), sprintf('%d rad/s, load 0 W (design point), \\Deltau_{\\zeta,nom} = %.0f °CA: error \\rightarrow actuator', ws, du)});
    nexttile; semilogx(w, 20*log10(abs(Cp(1,:))), 'Color',blue, 'LineWidth',1.6); grid on; hold on;
    mark(wth, sprintf('throttle wc = %.1f rad/s', wth), blue);  ylabel('|C_{th}| [dB re 1 %/(rad/s)]'); xlabel('\omega [rad/s]');
    title('Throttle: speed error \rightarrow throttle'); xlim([w(1) w(end)]);
    nexttile; semilogx(w, 20*log10(abs(Cp(2,:))), 'Color',red, 'LineWidth',1.6); grid on; hold on;
    mark(wig, sprintf('ignition wc = %.1f rad/s', wig), red);  ylabel('|C_{ig}| [dB re 1 degCA/(rad/s)]'); xlabel('\omega [rad/s]');
    title('Ignition: speed error \rightarrow ignition'); xlim([w(1) w(end)]);
    nexttile; semilogx(w, 20*log10(abs(Lth)), 'Color',blue, 'LineWidth',1.6); grid on; hold on; yline(0,'k-');
    if ~isnan(wth), plot(wth, 0, 'o', 'Color',blue, 'MarkerFaceColor',blue, 'MarkerSize',9); text(wth*1.15, 6, sprintf('throttle wc = %.1f rad/s', wth), 'Color',blue, 'FontWeight','bold'); end
    ylabel('|L_{th}| [dB]'); xlabel('\omega [rad/s]'); title('Throttle loop gain'); ylim([-60 50]); xlim([w(1) w(end)]);
    nexttile; semilogx(w, 20*log10(abs(Lig)), 'Color',red, 'LineWidth',1.6); grid on; hold on; yline(0,'k-');
    if ~isnan(wig), plot(wig, 0, 's', 'Color',red, 'MarkerFaceColor',red, 'MarkerSize',9); text(wig*1.15, 6, sprintf('ignition wc = %.1f rad/s', wig), 'Color',red, 'FontWeight','bold'); end
    ylabel('|L_{ig}| [dB]'); xlabel('\omega [rad/s]'); title('Ignition loop gain'); ylim([-60 50]); xlim([w(1) w(end)]);
    exportgraphics(f, fullfile(fig, sprintf('ta_style_%s.png', lab(i))), 'Resolution', 130);  close(f);

    % stability: Nyquist per operating point + mu bars (design point first)
    P = [ws 0; ws 1150; ops];   nP = size(P,1);   mu = zeros(nP,1);   st = true(nP,1);   names = strings(nP,1);
    f = figure('Color','w','Position',[50 50 1650 820]);
    tl = tiledlayout(f, 1, 2, 'TileSpacing','compact', 'Padding','compact');
    title(tl, sprintf('%s: stability criterion min|1+L| \\geq 0.5 (manual p. 33; required at the design point), %s', lab(i), mdl));
    a1 = nexttile; hold on; grid on; axis equal; cl = lines(nP);
    for p = 1:nP
        [G2, Cp2, stb] = loopParts(c, E, P(p,1), P(p,2), wn);   L = sum(G2.*Cp2, 1);
        mu(p) = min(abs(1+L));   st(p) = stb;
        names(p) = sprintf('%d rad/s, %d W', P(p,1), P(p,2));   if p <= 2, names(p) = names(p) + " (design)"; end
        ls = '-';  if ~stb, ls = '--'; end
        plot(real(L), imag(L), ls, 'Color',cl(p,:), 'LineWidth',1.4, 'DisplayName',sprintf('%s: mu = %.3f', names(p), mu(p)));
    end
    th = linspace(0, 2*pi, 200);  plot(-1+0.5*cos(th), 0.5*sin(th), 'k--', 'DisplayName','|1+L| = 0.5');
    plot(-1, 0, 'k+', 'MarkerSize',14, 'LineWidth',2, 'HandleVisibility','off');
    xlim([-3 1.5]); ylim([-2.5 1.5]); xlabel('Re L'); ylabel('Im L'); legend('Location','southeast', 'FontSize',8);
    title('Nyquist of L (dashed = closed loop unstable)');
    a2 = nexttile; hold on; grid on;
    b = bar(categorical(names, names), mu, 'FaceColor','flat');
    for p = 1:nP
        if ~st(p), b.CData(p,:) = red; elseif mu(p) < 0.5, b.CData(p,:) = yel; else, b.CData(p,:) = grn; end
    end
    text(1:nP, mu + 0.02, compose('%.3f', mu), 'HorizontalAlignment','center');
    yline(0.5, 'k--', 'requirement 0.5', 'LabelHorizontalAlignment','left');  ylim([0 1]);  ylabel('\mu = min|1+L|');
    title({'\mu per operating point', 'red = unstable, yellow = stable but \mu < 0.5, green = ok'});
    exportgraphics(f, fullfile(fig, sprintf('stability_%s.png', lab(i))), 'Resolution', 130);  close(f);
end

%% ---------------- per controller: simulated run on the profile of 30.11 (run 13) ----------------
me = load(fullfile(E.m3, 'TestBench_3011', 'results3011', 'ctrltest_0013.mat')).meas;
tm = me.time(:);   ul = double(me.u_l.signals.values(:));   Pl = double(me.P_l.signals.values(:));
S = cell(n,1);
for i = 1:n
    T = eval_nonlinear(C{i}, E, runs=13, seed=1);   r = T.R(1);   S{i} = r;   c = C{i};
    f = figure('Color','w','Position',[50 50 1520 1390]);
    tl = tiledlayout(f, 4, 1, 'TileSpacing','compact', 'Padding','compact');
    title(tl, sprintf('simulated ctrltest\\_0013 profile  -  %s  (\\Deltau_{\\zeta,nom} = %.0f °CA, \\omega_{nom} = %.0f rad/s),  J = %.0f  (%s)', ...
          lab(i), c.ISCS_Tu(2,2), c.ISCS_Ty, r.J, 'calibrated model, seed 1'));
    nexttile; plot(r.t_sim, r.w_sim, 'Color',blue); hold on; grid on;
    plot(r.t_meas, r.wref, '--', 'Color',red, 'LineWidth',1.5); yline(50, 'r:', 'stall limit', 'LabelHorizontalAlignment','left');
    ylabel('\omega_e [rad/s]'); ylim([50 210]); legend({'simulated','reference'}, 'Location','southeast'); xlim([0 tm(end)]);
    nexttile; plot(r.t_sim, r.ua_sim, 'Color',blue); grid on; ylabel('u_\alpha [%]'); xlim([0 tm(end)]);
    nexttile; plot(r.t_sim, r.du_sim, 'Color',blue); hold on; grid on; yline(c.ISCS_Tu(2,2), 'k:', '\Deltau_{nom}');
    ylabel('\Deltau_\zeta [°CA]'); ylim([-50 0]); xlim([0 tm(end)]);
    nexttile; yyaxis left; plot(tm, Pl/1e3, 'Color',blue); ylabel('P_l [kW] (measured)'); ylim([-0.5 1.5]);
    yyaxis right; plot(tm, ul, 'Color',red, 'LineWidth',1.3); ylabel('u_l [-]'); ylim([-0.1 1.35]); grid on; xlabel('t [s]'); xlim([0 tm(end)]);
    exportgraphics(f, fullfile(fig, sprintf('run0013_%s.png', lab(i))), 'Resolution', 110);  close(f);
end
f = figure('Color','w','Position',[50 50 1520 620]);  hold on; grid on;
r0 = S{1};   plot(r0.t_meas, r0.w_meas, 'Color',[0.7 0.7 0.7], 'DisplayName','c12 measured on the bench (30.11)');
plot(r0.t_meas, r0.wref, 'k--', 'LineWidth',1.5, 'DisplayName','reference');
cl = [repmat(blue,4,1); repmat(red,4,1); repmat(grn,2,1)];
for i = 1:n, plot(S{i}.t_sim, S{i}.w_sim, 'Color',cl(min(i,10),:), 'DisplayName',sprintf('%s  J = %.0f', lab(i), S{i}.J)); end
yline(50, 'r:', 'HandleVisibility','off');  ylim([40 220]);  xlim([0 tm(end)]);  xlabel('t [s]');  ylabel('\omega_e [rad/s]');
legend('Location','eastoutside');
title({'Profile of the last bench session (ctrltest\_0013): all 10 controllers simulated on the calibrated model (seed 1)', ...
       'blue = \Deltau_{nom} -36 °CA (c01-c04), orange = -38 °CA (c05-c08), green = -40 °CA (c09-c10)'});
exportgraphics(f, fullfile(fig, 'run0013_all.png'), 'Resolution', 130);  close(f);
fprintf('figures saved in %s\n', fig);

%% ---------------- local functions ----------------
function [G, Cp, stb] = loopParts(c, E, ws, Pw, w)
% plant (calibrated, linearized at ws, the controller's nominal ignition, constant-power load Pw) with bench sensor, +1 ignition
% revolution and 1-sample delay, discretized; controller in physical units. G, Cp: 2 x numel(w) frequency responses.
k = E.k;  k.k_zeta = k.k_zeta*E.mdl.kz;
L0 = linplant(E.identJ, k, E.amb, ws, c.ISCS_Tu(2,2), Pw);
[nn, dd] = pade(E.mdl.nrev*2*pi/ws, 4);   Pc = L0.sens*L0.sys*blkdiag(1, tf(nn, dd));
Pd = c2d(ss(Pc), E.Ts, 'zoh');   Pd.InputDelay = [1; 1];   Pd = absorbDelay(Pd);
Cz = ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Tu*c.ISCS_Cd/c.ISCS_Ty, c.ISCS_Tu*c.ISCS_Dd/c.ISCS_Ty, E.Ts);
G = squeeze(freqresp(Pd, w));   Cp = squeeze(freqresp(Cz, w));   stb = isstable(feedback(Pd*Cz, 1));
end
function wc = lastCross(w, L)
i = find(diff(sign(abs(L) - 1)) ~= 0);   if isempty(i), wc = NaN; else, wc = w(i(end)); end
end
function mark(wx, s, col)
if isnan(wx), return, end
xline(wx, '--', 'Color',col, 'HandleVisibility','off');   yl = ylim;   text(wx, yl(2) - 0.05*diff(yl), s + "  ", 'Color',col, 'FontWeight','bold', 'HorizontalAlignment','right');
end
