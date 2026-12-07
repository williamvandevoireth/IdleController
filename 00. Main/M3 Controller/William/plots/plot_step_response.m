%% plot_step_response.m  -  closed-loop step response of a competition controller, crossover frequencies in the panel titles
% Step in the speed reference r [rad/s] (error e = r - y goes into the controller). Three panels per operating point:
%     speed y  |  throttle command u_alpha  |  ignition command du      (deviations from the nominal point)
% Titles: throttle panel = throttle loop crossover wc, ignition panel = ignition loop crossover wc, speed panel = total loop wc.
% LINEAR simulation: discrete controller of the .mat file (what runs on the ECU) + bench-identified plant linearized at the
% operating point (LinModels_bench.mat) + bench speed sensor + 1-sample delay, same loop as freq_analysis. No actuator limits, no noise,
% no stall: a linear model cannot show those. If the closed loop is unstable the response diverges; the title says so.
% Saves one PNG per operating point next to this script. Does not modify any model or controller file.

here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));  base = fileparts(m3);
pd = fullfile(base, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep));
main                                                     % loads constants; it CLEARS the workspace, so everything below is set after it
here = fileparts(mfilename('fullpath'));  m3 = fileparts(fileparts(here));

%% ---- settings ----
ctrlFile = fullfile(m3, 'Best candidates', 'controller1_Leon_Jeremie.mat');
cases    = [140 0;       % [speed rad/s, load W]  one figure per row
            100 1200];
stepSize = 10;           % rad/s   size of the reference step
tEnd     = 10;           % s       simulated time
[~, ctrlName] = fileparts(ctrlFile);

%% ---- data ----
R   = freq_analysis({ctrlFile}, plots="none");           % controller frequency response (grid w, Cth, Cig) and margins
S   = load('LinModels_bench.mat');  Lm = load('LinModel_bench.mat');
amb = struct('theta_a',Lm.theta_a_nom,'p_a',Lm.p_a_nom,'theta_m',Lm.theta_m_nom,'p_e',Lm.p_e_nom);
c   = load(ctrlFile);  k = constants;
Ts  = 1e-3;                                              % bench sample time
w   = R(1).w(:).';  Cth = R(1).Cth;  Cig = R(1).Cig;
% controller in physical units: input speed error [rad/s], outputs [% ; degCA]  (as in freq_analysis)
Cz  = ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Tu*c.ISCS_Cd/c.ISCS_Ty, c.ISCS_Tu*c.ISCS_Dd/c.ISCS_Ty, Ts);
cross = @(L) find(diff(sign(abs(L)-1)) ~= 0);            % indices where |L| crosses 1 (0 dB)
t = (0:Ts:tEnd).';
blue = [0 0.45 0.74];  red = [0.85 0.33 0.1];  grey = [0.3 0.3 0.3];

for n = 1:size(cases,1)
    speed = cases(n,1);  loadW = cases(n,2);
    L0 = linplant(S.ident, k, amb, speed, c.ISCS_Tu(2,2), loadW);

    % crossover frequencies of the throttle and ignition loops (frequency domain, as in plot_ta_style)
    G   = freqresp(L0.sysSens, w);
    Lth = squeeze(G(1,1,:)).' .* exp(-1j*w*Ts) .* Cth;
    Lig = squeeze(G(1,2,:)).' .* exp(-1j*w*Ts) .* Cig;
    it = cross(Lth);  ii = cross(Lig);  itot = cross(Lth + Lig);
    if isempty(it) || isempty(ii) || isempty(itot), error('%g rad/s, %g W: no 0 dB crossing found', speed, loadW); end
    wct = w(it(1));  wci = w(ii(1));  wctot = w(itot(1));

    % closed loop: r -> [y; u_alpha; du]
    Pd = c2d(L0.sysSens, Ts, 'zoh');                      % plant incl. sensor
    Pd.InputDelay = [1; 1];                               % 1-sample delay (samples)
    Pd = absorbDelay(Pd);
    U  = feedback(Cz, Pd);                                % r -> [u_alpha; du]   (C*S)
    Y  = Pd*U;                                            % r -> y               (T)
    cl = feedback(Pd*Cz, 1);
    stable = isstable(cl);
    kc = find([R(1).cases.speed]==speed & [R(1).cases.load]==loadW, 1);
    fprintf('%g rad/s, %g W: wc throttle %.1f, ignition %.1f, total %.1f rad/s | closed loop stable: %d (freq_analysis: %d), mu = %.3f\n', ...
            speed, loadW, wct, wci, wctot, stable, R(1).cases(kc).stable, R(1).cases(kc).mu);

    y  = step(stepSize*Y, t);  u = step(stepSize*U, t);   % u: columns [u_alpha, du]
    if stable, tag = 'stable'; else, tag = 'UNSTABLE (response diverges)'; end

    f = figure('Color','w','Position',[80 80 1350 440]);
    tl = tiledlayout(f, 1, 3, 'TileSpacing','compact', 'Padding','compact');
    title(tl, sprintf('%s, %g rad/s, load %g W, reference step %g rad/s: closed loop %s, mu = %.3f', ...
          strrep(ctrlName,'_','\_'), speed, loadW, stepSize, tag, R(1).cases(kc).mu));

    ax = nexttile; plot(t, y, 'LineWidth',1.6, 'Color',grey); hold on; yline(stepSize, 'k:'); grid on
    xlabel('t [s]'); ylabel('speed deviation [rad/s]'); title(sprintf('Speed, total wc = %.1f rad/s', wctot));
    if ~stable, ylim(ax, [-3 3]*stepSize); end

    ax = nexttile; plot(t, u(:,1), 'LineWidth',1.6, 'Color',blue); grid on
    xlabel('t [s]'); ylabel('throttle deviation [%]'); title(sprintf('Throttle command, wc = %.1f rad/s', wct));
    if ~stable, ylim(ax, [-1 1]*max(1, 3*abs(u(round(end/10),1)))); end

    ax = nexttile; plot(t, u(:,2), 'LineWidth',1.6, 'Color',red); grid on
    xlabel('t [s]'); ylabel('ignition deviation [degCA]'); title(sprintf('Ignition command, wc = %.1f rad/s', wci));
    if ~stable, ylim(ax, [-1 1]*max(5, 3*abs(u(round(end/10),2)))); end

    out = fullfile(here, sprintf('step_%s_%g_%g.png', ctrlName, speed, loadW));
    exportgraphics(f, out, 'Resolution', 150);
    fprintf('saved %s\n', out);
end
