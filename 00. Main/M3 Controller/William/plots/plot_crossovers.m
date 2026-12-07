%% plot_crossovers.m  -  throttle and ignition loop crossover frequencies of a competition controller
% Plots |L_throttle|, |L_ignition| and |L_total| of the loop (bench speed sensor + 1-sample delay included),
% marks the 0 dB crossings and writes the frequencies on the plot. Saves a PNG next to this script.
% L_throttle = G11*C_th,  L_ignition = G12*C_ig,  L_total = L_throttle + L_ignition (same as freq_analysis).
% Plant: bench-identified model from LinModels_bench.mat (the identification of the last LinSweep_bench run).
% Run time: a few seconds. Does not modify any model or controller file.

here = fileparts(mfilename('fullpath'));                 % .../M3 Controller/William
m3 = fileparts(fileparts(here));                                  % .../M3 Controller
base = fileparts(m3);                                    % .../00. Main
pd = fullfile(base, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep));
main                                                     % loads constants; it CLEARS the workspace, so everything below is set after it
here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));

%% ---- settings ----
ctrlFile = fullfile(m3, 'Best candidates', 'controller1_Leon_Jeremie.mat');
speed    = 100;      % rad/s   operating point
loadW    = 1200;     % W       constant-power load (0 = off)
Ts       = 1e-3;     % s       bench sample time (1-sample delay)
[~, ctrlName] = fileparts(ctrlFile);
outFile  = fullfile(here, sprintf('crossovers_%s_%g_%g.png', ctrlName, speed, loadW));

%% ---- loop quantities ----
R   = freq_analysis({ctrlFile}, plots="none", speed=speed, load=loadW);   % controller response, frequency grid, margins
S   = load('LinModels_bench.mat');  Lm = load('LinModel_bench.mat');
amb = struct('theta_a',Lm.theta_a_nom,'p_a',Lm.p_a_nom,'theta_m',Lm.theta_m_nom,'p_e',Lm.p_e_nom);
c   = load(ctrlFile);  k = constants;
L0  = linplant(S.ident, k, amb, speed, c.ISCS_Tu(2,2), loadW);           % plant incl. bench speed sensor (sysSens)
w   = R(1).w(:).';
G   = freqresp(L0.sysSens, w);                                           % 1 x 2 x Nw: speed per [throttle, ignition]
Lth = squeeze(G(1,1,:)).' .* exp(-1j*w*Ts) .* R(1).Cth;                  % throttle loop
Lig = squeeze(G(1,2,:)).' .* exp(-1j*w*Ts) .* R(1).Cig;                  % ignition loop
Ltot = Lth + Lig;

cross = @(L) find(diff(sign(abs(L)-1)) ~= 0);                            % indices where |L| crosses 1 (0 dB)
it = cross(Lth);  ii = cross(Lig);  itot = cross(Ltot);
kc = find([R(1).cases.speed]==speed & [R(1).cases.load]==loadW, 1);
fprintf('wc throttle: %s rad/s\n', mat2str(w(it),3));
fprintf('wc ignition: %s rad/s\n', mat2str(w(ii),3));
fprintf('wc total   : %s rad/s   (freq_analysis: %s)\n', mat2str(w(itot),3), mat2str(R(1).cases(kc).wc,3));
if numel(it) ~= 1 || numel(ii) ~= 1
    warning('more than one 0 dB crossing found (throttle %d, ignition %d); only the first is labelled.', numel(it), numel(ii));
end

%% ---- plot ----
blue = [0 0.45 0.74];  red = [0.85 0.33 0.1];
f = figure('Color','w','Position',[100 100 900 560]);
semilogx(w, 20*log10(abs(Lth)),  'LineWidth',1.6, 'Color',blue, 'DisplayName','throttle loop |G_{11} C_{th}|'); hold on
semilogx(w, 20*log10(abs(Lig)),  'LineWidth',1.6, 'Color',red,  'DisplayName','ignition loop |G_{12} C_{ig}|');
semilogx(w, 20*log10(abs(Ltot)), '--', 'LineWidth',1.1, 'Color',[0.4 0.4 0.4], 'DisplayName','total loop |L|');
yline(0, 'k-', 'HandleVisibility','off');  grid on
plot(w(it(1)), 0, 'o', 'MarkerSize',8, 'MarkerFaceColor',blue, 'Color',blue, 'HandleVisibility','off');
plot(w(ii(1)), 0, 's', 'MarkerSize',8, 'MarkerFaceColor',red,  'Color',red,  'HandleVisibility','off');
text(w(it(1)),  4, sprintf('  throttle wc = %.1f rad/s', w(it(1))), 'Color',blue, 'FontWeight','bold');
text(w(ii(1)), -6, sprintf('  ignition wc = %.1f rad/s', w(ii(1))), 'Color',red,  'FontWeight','bold');
xlabel('\omega [rad/s]');  ylabel('magnitude [dB]');  xlim([0.01 300]);  ylim([-60 50]);  legend('Location','southwest');
if R(1).cases(kc).stable, st = 'stable'; else, st = 'unstable'; end
title({sprintf('%s, %g rad/s, load %g W, bench sensor + 1-sample delay', strrep(R(1).name,'_','\_'), speed, loadW), ...
       sprintf('total wc = %.1f rad/s, mu = %.3f (need >= 0.5), %s', w(itot(1)), R(1).cases(kc).mu, st)});
exportgraphics(f, outFile, 'Resolution', 150);
fprintf('saved %s\n', outFile);
