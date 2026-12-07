%% plot_ta_style.m  -  throttle / ignition crossover figure and stability-criterion figure of a competition controller
% Figure 1 (one operating point):  columns = throttle | ignition
%     top row    : controller gain, speed error -> actuator, |C|  (throttle in %/(rad/s), ignition in degCA/(rad/s))
%     bottom row : loop gain of that path, |L_path| = |G*C|, with the 0 dB crossing and its frequency written on it
% Figure 2 (whole controller, all operating points):  stability criterion of the manual (p. 33)
%     left  : Nyquist of L = P*C for every speed/load, with the circle |1+L| = 0.5 around -1
%     right : mu = min|1+L| per operating point against the requirement 0.5, unstable cases marked
% Loop = bench speed sensor + 1-sample delay + plant of LinModels_bench.mat (same as freq_analysis). Saves two PNGs next to this script.
% Does not modify any model or controller file. Run time: a few seconds.

here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));  base = fileparts(m3);
pd = fullfile(base, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep));
main                                                     % loads constants; it CLEARS the workspace, so everything below is set after it
here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));

%% ---- settings ----
ctrlFile = fullfile(m3, 'Best candidates', 'controller1_Leon_Jeremie.mat');
speed    = 100;      % rad/s   operating point of figure 1
loadW    = 1200;     % W       constant-power load of figure 1 (0 = off)
Ts       = 1e-3;     % s       bench sample time (1-sample delay)
muReq    = 0.5;      %         requirement min|1+L| >= 0.5 (manual p. 33)
[~, ctrlName] = fileparts(ctrlFile);

%% ---- data ----
R   = freq_analysis({ctrlFile}, plots="none");           % controller response, frequency grid, all 8 loop cases
S   = load('LinModels_bench.mat');  Lm = load('LinModel_bench.mat');
amb = struct('theta_a',Lm.theta_a_nom,'p_a',Lm.p_a_nom,'theta_m',Lm.theta_m_nom,'p_e',Lm.p_e_nom);
c   = load(ctrlFile);  k = constants;
w   = R(1).w(:).';  Cth = R(1).Cth;  Cig = R(1).Cig;  cs = R(1).cases;
L0  = linplant(S.ident, k, amb, speed, c.ISCS_Tu(2,2), loadW);
G   = freqresp(L0.sysSens, w);
Lth = squeeze(G(1,1,:)).' .* exp(-1j*w*Ts) .* Cth;       % throttle loop  G11*C_th
Lig = squeeze(G(1,2,:)).' .* exp(-1j*w*Ts) .* Cig;       % ignition loop  G12*C_ig
cross = @(L) find(diff(sign(abs(L)-1)) ~= 0);            % indices where |L| crosses 1 (0 dB)
it = cross(Lth);  ii = cross(Lig);
if isempty(it) || isempty(ii), error('no 0 dB crossing found for one of the paths'); end
if numel(it) > 1 || numel(ii) > 1, warning('several 0 dB crossings (throttle %d, ignition %d); the first is labelled.', numel(it), numel(ii)); end
wct = w(it(1));  wci = w(ii(1));
dB  = @(x) 20*log10(abs(x));
blue = [0 0.45 0.74];  red = [0.85 0.33 0.1];
fprintf('operating point %g rad/s, %g W:  wc throttle %.1f rad/s,  wc ignition %.1f rad/s\n', speed, loadW, wct, wci);

%% ---- figure 1: throttle | ignition ----
f1 = figure('Color','w','Position',[80 80 1100 700]);
tl = tiledlayout(f1, 2, 2, 'TileSpacing','compact', 'Padding','compact');
title(tl, sprintf('%s, %g rad/s, load %g W: error \\rightarrow actuator', strrep(ctrlName,'_','\_'), speed, loadW));

nexttile; semilogx(w, dB(Cth), 'LineWidth',1.6, 'Color',blue); grid on; hold on
xline(wct, '--', sprintf('throttle wc = %.1f rad/s', wct), 'Color',blue, 'LabelOrientation','horizontal', 'LabelVerticalAlignment','top', 'LabelHorizontalAlignment','left', 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|C_{th}| [dB re 1 %/(rad/s)]'); title('Throttle: speed error \rightarrow throttle'); xlim([0.01 300]);

nexttile; semilogx(w, dB(Cig), 'LineWidth',1.6, 'Color',red); grid on; hold on
xline(wci, '--', sprintf('ignition wc = %.1f rad/s', wci), 'Color',red, 'LabelOrientation','horizontal', 'LabelVerticalAlignment','top', 'LabelHorizontalAlignment','right', 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|C_{ig}| [dB re 1 degCA/(rad/s)]'); title('Ignition: speed error \rightarrow ignition'); xlim([0.01 300]); ylim([min(dB(Cig(w<=300)))-0.5, max(dB(Cig(w<=300)))+2.5]);

nexttile; semilogx(w, dB(Lth), 'LineWidth',1.6, 'Color',blue); grid on; hold on
yline(0, 'k-'); plot(wct, 0, 'o', 'MarkerSize',8, 'MarkerFaceColor',blue, 'Color',blue);
text(wct, 6, sprintf('  throttle wc = %.1f rad/s', wct), 'Color',blue, 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|L_{th}| = |G_{11} C_{th}| [dB]'); title('Throttle loop gain'); xlim([0.01 300]); ylim([-60 50]);

nexttile; semilogx(w, dB(Lig), 'LineWidth',1.6, 'Color',red); grid on; hold on
yline(0, 'k-'); plot(wci, 0, 's', 'MarkerSize',8, 'MarkerFaceColor',red, 'Color',red);
text(wci, 6, sprintf('  ignition wc = %.1f rad/s', wci), 'Color',red, 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|L_{ig}| = |G_{12} C_{ig}| [dB]'); title('Ignition loop gain'); xlim([0.01 300]); ylim([-60 50]);

%% ---- figure 2: stability criterion of the whole controller ----
f2 = figure('Color','w','Position',[120 120 1150 520]);
tl2 = tiledlayout(f2, 1, 2, 'TileSpacing','compact', 'Padding','compact');
title(tl2, sprintf('%s: stability criterion min|1+L| \\geq %.1f (manual p. 33), bench sensor + 1-sample delay', strrep(ctrlName,'_','\_'), muReq));
col = lines(numel(cs));
ax1 = nexttile; hold on; grid on; axis equal
for j = 1:numel(cs)
    L = cs(j).L(:).';
    if cs(j).stable, ls = '-'; else, ls = '--'; end
    plot(real(L), imag(L), ls, 'Color',col(j,:), 'LineWidth',1.4, ...
         'DisplayName', sprintf('%g rad/s, %g W: mu = %.3f', cs(j).speed, cs(j).load, cs(j).mu));
end
th = linspace(0, 2*pi, 200);
plot(-1 + muReq*cos(th), muReq*sin(th), 'k--', 'LineWidth',1.2, 'DisplayName', sprintf('|1+L| = %.1f', muReq));
plot(-1, 0, 'k+', 'MarkerSize',12, 'LineWidth',2, 'HandleVisibility','off');
xlim([-3 1.5]); ylim([-2.5 1.5]); xlabel('Re L'); ylabel('Im L'); title('Nyquist of L (dashed = closed loop unstable)');
legend('Location','southeast', 'FontSize',8);

ax2 = nexttile; hold on; grid on
mu = [cs.mu];  lab = arrayfun(@(s) sprintf('%g rad/s, %g W', s.speed, s.load), cs, 'UniformOutput', false);
b = bar(categorical(lab, lab), mu, 'FaceColor','flat');
for j = 1:numel(cs)
    if ~cs(j).stable, b.CData(j,:) = [0.85 0.33 0.1]; elseif mu(j) < muReq, b.CData(j,:) = [0.93 0.69 0.13]; else, b.CData(j,:) = [0.47 0.67 0.19]; end
end
yline(muReq, 'k--', sprintf('requirement %.1f', muReq), 'LineWidth',1.2, 'LabelHorizontalAlignment','left');
text(1:numel(cs), mu + 0.02, arrayfun(@(x) sprintf('%.3f', x), mu, 'UniformOutput', false), 'HorizontalAlignment','center');
ylabel('\mu = min|1+L|'); ylim([0 max(0.6, 1.15*max(mu))]);
title({'\mu per operating point', 'red = unstable, yellow = stable but \mu < requirement, green = ok'});

%% ---- save ----
out1 = fullfile(here, sprintf('ta_style_%s_%g_%g.png', ctrlName, speed, loadW));
out2 = fullfile(here, sprintf('stability_%s.png', ctrlName));
exportgraphics(f1, out1, 'Resolution', 150);  exportgraphics(f2, out2, 'Resolution', 150);
fprintf('saved %s\nsaved %s\n', out1, out2);
