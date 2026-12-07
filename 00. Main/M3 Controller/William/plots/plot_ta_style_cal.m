%% plot_ta_style_cal.m  -  same figure as plot_ta_style.m, but on Jeremie's calibrated bench model
% Top row: controller gain speed error -> throttle / ignition. Bottom row: loop gain of each path with the 0 dB crossing written on it.
% Loop construction copied from Jeremie/check_controller.m (same numbers as its table):
%   plant = Engine_Plant_Norm linearized at the speed and the controller's nominal ignition (lin_cal, k_zeta x1.6 dynamic, Vm x0.67),
%   constant-power load linearized, measurement delay = one revolution (2*pi/omega), bench 1-sample delay after the controller,
%   ignition path with one extra crank revolution of delay.  Crossover = LAST crossing of |L| = 1 (as in check_controller).
% Uses lin_cal.m from Jeremie/ (adds its cache file LinModels_cal_Jeremie.mat there if the point is not cached yet).
% Does not modify any model or controller file. Saves a PNG next to this script.

here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));  base = fileparts(m3);
pd = fullfile(base, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep), fullfile(m3,'Jeremie'));
main                                                     % loads constants; it CLEARS the workspace, so everything below is set after it
here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));

%% ---- settings ----
ctrlFile = fullfile(m3, 'Best candidates', 'controller1_Leon_Jeremie.mat');
speed    = 100;      % rad/s   operating point (Jeremie's check_controller uses 84, 105, 157; other speeds are linearized on first use, ~40 s)
loadW    = 1200;     % W       constant-power load (0 = off)
kzStatic = 1;  kzDyn = 1.6;  vmScale = 0.67;  nrevIgn = 1;  xdMeas = 0;   % Jeremie's calibration (check_controller defaults)
Ts       = 1e-3;
[~, ctrlName] = fileparts(ctrlFile);

%% ---- loop ----
c   = load(ctrlFile);  k = constants;  S = load('LinModels_bench.mat');  idn = S.ident;
w   = logspace(-1, 2.5, 2500).';   z = exp(1j*w*Ts);
du  = c.ISCS_Tu(2,2);
Lm  = lin_cal(speed, du, kzStatic, vmScale, kzDyn);
A   = Lm.A;  iw = find(abs(Lm.C) > 0.5, 1);
A(iw,iw) = A(iw,iw) + loadW/(Lm.omega_e_nom^2*k.eta_gen*idn.Theta_e);
[Tb, A] = balance(A);  Bp = Tb\Lm.B;  Cp = Lm.C*Tb;
Sc  = diag([c.ISCS_Tu(1,1)/Lm.u_alpha_nom, c.ISCS_Tu(2,2)/Lm.delta_u_nom]) * (Lm.omega_e_nom/c.ISCS_Ty);
Cf  = zeros(2, numel(w));
for i = 1:numel(w), Cf(:,i) = (c.ISCS_Cd*((z(i)*eye(size(c.ISCS_Ad,1)) - c.ISCS_Ad)\c.ISCS_Bd) + c.ISCS_Dd)/z(i); end
Pf  = zeros(2, numel(w));
for i = 1:numel(w), Pf(:,i) = (Cp*((1j*w(i)*eye(size(A,1)) - A)\Bp) + Lm.D).'; end
tau = 2*pi/Lm.omega_e_nom + xdMeas;   tig = nrevIgn*2*pi/Lm.omega_e_nom;
dl  = exp(-1j*w*tau).';   dlz = exp(-1j*w*tig).';
w   = w.';
La  = Pf(1,:).*Sc(1,1).*Cf(1,:).*dl;                     % throttle loop
Lz  = Pf(2,:).*Sc(2,2).*Cf(2,:).*dl.*dlz;                % ignition loop
Ca  = abs(Cf(1,:))*c.ISCS_Tu(1,1)/c.ISCS_Ty;             % |C_th|  [% per rad/s]
Cz  = abs(Cf(2,:))*abs(c.ISCS_Tu(2,2))/c.ISCS_Ty;        % |C_ig|  [degCA per rad/s]

lastCross = @(L) find(diff(sign(abs(L)-1)) ~= 0, 1, 'last');
ia = lastCross(La);  iz = lastCross(Lz);  it = lastCross(La + Lz);
if isempty(ia) || isempty(iz), error('no 0 dB crossing found'); end
wca = w(ia);  wcz = w(iz);
fprintf('%g rad/s (nominal %.1f), %g W: wc throttle %.1f rad/s, wc ignition %.1f rad/s, total %.1f rad/s\n', speed, Lm.omega_e_nom, loadW, wca, wcz, w(it));
dB = @(x) 20*log10(abs(x));  blue = [0 0.45 0.74];  red = [0.85 0.33 0.1];

%% ---- figure ----
f = figure('Color','w','Position',[80 80 1100 700]);
tl = tiledlayout(f, 2, 2, 'TileSpacing','compact', 'Padding','compact');
title(tl, {sprintf('%s on Jeremie''s calibrated model (k_\\zeta x%g dyn., V_m x%g, +%g rev. ign. delay)', strrep(ctrlName,'_','\_'), kzDyn, vmScale, nrevIgn), ...
           sprintf('%g rad/s, load %g W: error \\rightarrow actuator', speed, loadW)});

nexttile; semilogx(w, dB(Ca), 'LineWidth',1.6, 'Color',blue); grid on; hold on
xline(wca, '--', sprintf('throttle wc = %.1f rad/s', wca), 'Color',blue, 'LabelOrientation','horizontal', 'LabelVerticalAlignment','top', 'LabelHorizontalAlignment','left', 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|C_{th}| [dB re 1 %/(rad/s)]'); title('Throttle: speed error \rightarrow throttle'); xlim([0.1 300]);

nexttile; semilogx(w, dB(Cz), 'LineWidth',1.6, 'Color',red); grid on; hold on
xline(wcz, '--', sprintf('ignition wc = %.1f rad/s', wcz), 'Color',red, 'LabelOrientation','horizontal', 'LabelVerticalAlignment','top', 'LabelHorizontalAlignment','right', 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|C_{ig}| [dB re 1 degCA/(rad/s)]'); title('Ignition: speed error \rightarrow ignition'); xlim([0.1 300]);
ylim([min(dB(Cz))-0.5, max(dB(Cz))+2.5]);

nexttile; semilogx(w, dB(La), 'LineWidth',1.6, 'Color',blue); grid on; hold on
yline(0, 'k-'); plot(wca, 0, 'o', 'MarkerSize',8, 'MarkerFaceColor',blue, 'Color',blue);
text(wca, 6, sprintf('  throttle wc = %.1f rad/s', wca), 'Color',blue, 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|L_{th}| [dB]'); title('Throttle loop gain'); xlim([0.1 300]); ylim([-60 50]);

nexttile; semilogx(w, dB(Lz), 'LineWidth',1.6, 'Color',red); grid on; hold on
yline(0, 'k-'); plot(wcz, 0, 's', 'MarkerSize',8, 'MarkerFaceColor',red, 'Color',red);
text(wcz, 6, sprintf('  ignition wc = %.1f rad/s', wcz), 'Color',red, 'FontWeight','bold');
xlabel('\omega [rad/s]'); ylabel('|L_{ig}| [dB]'); title('Ignition loop gain'); xlim([0.1 300]); ylim([-60 50]);

out = fullfile(here, sprintf('ta_style_cal_%s_%g_%g.png', ctrlName, speed, loadW));
exportgraphics(f, out, 'Resolution', 150);
fprintf('saved %s\n', out);
