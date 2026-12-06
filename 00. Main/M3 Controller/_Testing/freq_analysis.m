function R = freq_analysis(files, opt)
%FREQ_ANALYSIS  Frequency analysis of competition controllers: Bode, Nyquist, sensitivity, noise path.
%
%   freq_analysis('controller1_William.mat')                                 one controller, all figures
%   freq_analysis({'controller1_William.mat','controller1_Jeremie.mat'})     several: tables and overlaid comparison
%   R = freq_analysis(files, plots=["compare","nyquist"], speed=70, load=1200)
%
%   What is analysed: the DISCRETE matrices of the .mat file (what runs on the ECU), in physical units
%       C(z) = ISCS_Tu * [ISCS_Ad ISCS_Bd; ISCS_Cd ISCS_Dd] / ISCS_Ty      input: speed error [rad/s], outputs: [% ; degCA]
%   Plant P: bench-identified engine, linearized at the equilibrium of every speed, load off AND on (linplant.m;
%   differs from linmod on Engine_Plant_Norm by < 0.1 % at 100-200 rad/s). With the load on, the equilibrium itself is the loaded one.
%
%       L = P*C       loop gain (SISO, broken at the speed signal)
%       S = 1/(1+L)   load / model error -> speed. Small = rejected. |S| > 1 = amplified. max|S| = 1/mu
%       T = L/(1+L)   reference -> speed, and noise -> speed
%       C*S           speed noise (or reference) -> actuator command. High gain at high frequency = jitter = cost J
%
%   Figures (opt.plots, any subset of "controller","loop","nyquist","sens","noise","compare")
%       controller  Bode of C: throttle and ignition channel, all files overlaid
%       loop        Bode of L, one figure per controller, all speeds and loads
%       nyquist     Nyquist of L with the circle |1+L| = mu_req around -1 (manual p. 33)
%       sens        |S| and |T|, one figure per controller
%       noise       C*S from speed noise to throttle and ignition, next to the spectrum of the noise recorded on our bench
%       compare     the operating point (opt.speed, opt.load): L (Bode + Nyquist), S, T, C*S of all files in one figure
%
%   Printed: per controller the margins of every operating point and a summary line per controller. The last summary column,
%   "J_act lin", predicts the throttle part of the cost J from the LINEAR model: the recorded noise is filtered through C*S and
%   sum|diff(u_alpha)| is taken over 104 s (same window as test_controller, with noise scale opt.nscale = 1). It ignores
%   reference steps, load steps and actuator limits; compare it with J_act of test_controller to see how much of J is noise.
%
%   How to read the numbers
%       stable      closed loop stable (poles inside the unit circle). If the plant itself has P_unst unstable poles (low
%                   speed with load), the full Nyquist curve must circle -1 P_unst times counter-clockwise to be stable.
%       mu          min|1+L| = shortest distance of the Nyquist curve to -1. Requirement mu >= 0.5.
%       PM, DM      phase margin and delay margin: extra lag / extra dead time until instability (compare DM with the
%                   throttle lag of about 20 ms delay + 50 ms first order seen in our mass-flow data)
%       GM+ / GM-   the loop gain may be multiplied by up to GM+ and reduced down to GM- before instability
%       wc          highest gain crossover. Manual hint: <= 4 rad/s because of the noise
%
%   Options (name=value)
%       speeds [70 100 140 200]   rad/s      loads [0 1200]  W      mu_req 0.5
%       speed 100, load 1200      operating point of the "compare" figure
%       plots                     see above, "none" for tables only
%       export ""                 folder: save every figure there as PNG
%       nscale 1                  noise scale of "J_act lin"
%       sensor true               include the bench speed sensor (one revolution, linplant L.sysSens) and the bench's 1-sample
%                                 delay in the loop, as in Bench_ISCS.slx. false = old analysis (plant only)
arguments
    files
    opt.speeds (1,:) double = [70 100 140 200]
    opt.loads  (1,:) double = [0 1200]
    opt.mu_req (1,1) double = 0.5
    opt.speed  (1,1) double = 100
    opt.load   (1,1) double = 1200
    opt.plots  (1,:) string = ["controller","loop","nyquist","sens","noise","compare"]
    opt.export (1,1) string = ""
    opt.nscale (1,1) double = 1
    opt.sensor (1,1) logical = true
end
files = cellstr(files);   nF = numel(files);
here = fileparts(mfilename('fullpath'));
pd = fullfile(fileparts(fileparts(here)), {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep));

E  = getEnv();
Ts = 1e-3;
w  = logspace(-2, log10(0.999*pi/Ts), 3000);                 % rad/s, up to the Nyquist frequency of the controller

%% ---------------- computation ----------------
for f = 1:nF
    [c, name] = loadController(files{f});
    Cz = c.ISCS_Tu * ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, Ts) * (1/c.ISCS_Ty);
    Cf = freqresp(Cz, w);
    R(f).name = name;   R(f).w = w;   R(f).Cth = squeeze(Cf(1,1,:)).';   R(f).Cig = squeeze(Cf(2,1,:)).';   %#ok<AGROW>
    n = 0;
    for sp = opt.speeds
        for P = opt.loads
            n = n + 1;
            K(n) = loopCase(E, Cz, R(f).Cth, R(f).Cig, c.ISCS_Tu(2,2), sp, P, w, Ts, opt.sensor); %#ok<AGROW>
        end
    end
    R(f).cases = K;
    R(f).cmp = loopCase(E, Cz, R(f).Cth, R(f).Cig, c.ISCS_Tu(2,2), opt.speed, opt.load, w, Ts, opt.sensor);
    R(f).Jact_lin = noiseCost(E, Cz, c, Ts, opt.nscale, opt.sensor);

    fprintf('\n=== %s   (nominal %.0f rad/s, delta_u %g degCA, u_alpha %.2f %%)\n', name, c.ISCS_Ty, c.ISCS_Tu(2,2), c.ISCS_Tu(1,1));
    fprintf('  speed  load  P_unst stable     mu  max|S|  max|T|   PM[deg]   DM[ms]    GM+    GM-   wc[rad/s]\n');
    for i = 1:numel(K)
        k = K(i);
        fprintf('  %5.0f %5.0f  %6d %6d  %5.3f %6.2f %7.2f  %8.1f  %7.0f  %5.1f  %5.2f   %6.2f%s\n', ...
            k.speed, k.load, k.Punst, k.stable, k.mu, k.Ms, k.Mt, k.PM, 1e3*k.DM, k.GMup, k.GMdown, k.wc, ...
            flag(~k.stable || k.mu < opt.mu_req));
    end
end

fprintf('\n%-28s %6s %6s %8s %8s %8s | %-32s | %-32s | %9s\n', 'controller (worst case)', 'stable', 'mu', 'PM[deg]', 'DM[ms]', 'wc max', ...
        '|C_th| [%/(rad/s)] at 0.1 1 10 100', '|C_ign| [deg/(rad/s)] at 0.1 1 10 100', 'J_act lin');
fm = [0.1 1 10 100];
for f = 1:nF
    K = R(f).cases;
    R(f).stable = all([K.stable]);  R(f).mu = min([K.mu]);  R(f).PM = min([K.PM]);  R(f).DM = min([K.DM]);  R(f).wc = max([K.wc]);
    th = interp1(w, abs(R(f).Cth), fm);   ig = interp1(w, abs(R(f).Cig), fm);
    fprintf('%-28s %6d %6.3f %8.1f %8.0f %8.2f | %s | %s | %9.0f\n', R(f).name, R(f).stable, R(f).mu, R(f).PM, 1e3*R(f).DM, R(f).wc, ...
            sprintf('%7.3f ', th), sprintf('%7.3f ', ig), R(f).Jact_lin);
end

%% ---------------- figures ----------------
plots = opt.plots;   figs = gobjects(0);
if any(plots == "controller"), figs(end+1) = figController(R); end
for f = 1:nF
    if any(plots == "loop"),    figs(end+1) = figLoop(R(f));              end
    if any(plots == "nyquist"), figs(end+1) = figNyquist(R(f), opt);      end
    if any(plots == "sens"),    figs(end+1) = figSens(R(f), opt);         end
end
if any(plots == "noise"),   figs(end+1) = figNoise(E, R, Ts);             end
if any(plots == "compare"), figs(end+1) = figCompare(R, opt);             end
if opt.export ~= ""
    if ~isfolder(opt.export), mkdir(opt.export); end
    for i = 1:numel(figs)
        fn = regexprep(figs(i).Name, '[^A-Za-z0-9]+', '_');
        exportgraphics(figs(i), fullfile(opt.export, fn + ".png"), 'Resolution', 130);
    end
    fprintf('%d figures saved to %s\n', numel(figs), opt.export);
end
if nargout == 0, clear R, end
end

% =====================================================================================================================
function k = loopCase(E, Cz, Cth, Cig, du, sp, P, w, Ts, sensor)
L0 = linplant(E.ident, E.k, E.amb, sp, du, P);
Pd = measPlant(L0, Ts, sensor);
Lz = Pd*Cz;
cl = feedback(Lz, 1);
G  = freqresp(Pd, w);
Lw = squeeze(G(1,1,:)).'.*Cth + squeeze(G(1,2,:)).'.*Cig;
k.speed = sp;   k.load = P;   k.u_alpha = L0.u_alpha;   k.p_m = L0.pm;
k.Punst  = sum(real(pole(L0.sys)) > 1e-6);
k.stable = all(abs(pole(cl)) < 1);
k.L = Lw;   k.S = 1./(1+Lw);   k.T = Lw./(1+Lw);   k.CSth = Cth./(1+Lw);   k.CSig = Cig./(1+Lw);
k.mu = min(abs(1+Lw));   k.Ms = max(abs(k.S));   k.Mt = max(abs(k.T));
am = allmargin(Lz);
pmv = abs(am.PhaseMargin(isfinite(am.PhaseMargin)));   k.PM = min([pmv(:); Inf]);
dm  = am.DelayMargin(am.DelayMargin > 0)*Ts;           k.DM = min([dm(:);  Inf]);
gm  = am.GainMargin(:);   k.GMup = min([gm(gm > 1); Inf]);   k.GMdown = max([gm(gm < 1); 0]);
i = find(abs(Lw) >= 1, 1, 'last');   k.wc = NaN;   if ~isempty(i), k.wc = w(i); end
end

function Pd = measPlant(L0, Ts, sensor)
% plant from actuator commands to the speed the controller receives (zero-order hold of the ECU is exact)
if sensor, Pd = c2d(L0.sysSens, Ts, 'zoh')*tf(1, [1 0], Ts);   % + sensor and the bench's one-sample delay
else,      Pd = c2d(L0.sys, Ts, 'zoh');
end
end

function J = noiseCost(E, Cz, c, Ts, nscale, sensor)
% throttle activity caused by the recorded noise alone, linear closed loop at 140 rad/s without load
L0 = linplant(E.ident, E.k, E.amb, 140, c.ISCS_Tu(2,2), 0);
CS = feedback(Cz, measPlant(L0, Ts, sensor));         % noise -> [u_alpha; delta_u] (sign irrelevant for sum|diff|)
n  = nscale*E.noise(1:104001);
u  = lsim(CS, n, (0:numel(n)-1)'*Ts);
J  = sum(abs(diff(u(:,1))));
end

% =====================================================================================================================
function h = figController(R)
h = figure('Name', 'freq: controller Bode', 'Position', [60 60 1100 750]);   tl = tiledlayout(h, 2, 2);
names = strrep({R.name}, '_', '\_');   lab = {'throttle  C_{\alpha} [%/(rad/s)]', 'ignition  C_{\zeta} [degCA/(rad/s)]'};
for col = 1:2
    ax = nexttile(tl, col);   hold(ax, 'on');
    for f = 1:numel(R), G = pick(R(f), col); semilogx(ax, R(f).w, db(abs(G)), 'LineWidth', 1.2); end
    set(ax, 'XScale', 'log');   grid(ax, 'on');   ylabel(ax, 'magnitude [dB]');   title(ax, lab{col});
    if col == 1, legend(ax, names, 'Location', 'northeast'); end
    ax = nexttile(tl, col+2);   hold(ax, 'on');
    for f = 1:numel(R), G = pick(R(f), col); semilogx(ax, R(f).w, unwrap(angle(G))*180/pi, 'LineWidth', 1.2); end
    set(ax, 'XScale', 'log');   grid(ax, 'on');   ylabel(ax, 'phase [deg]');   xlabel(ax, '\omega [rad/s]');
end
title(tl, 'Controller C(z) in physical units: input speed error, output actuator command');
end

function G = pick(r, col), if col == 1, G = r.Cth; else, G = r.Cig; end, end

function h = figLoop(r)
h = figure('Name', ['freq: loop Bode ' r.name], 'Position', [90 90 900 700]);   tl = tiledlayout(h, 2, 1);
[col, sty, leg] = styles(r.cases);
ax1 = nexttile(tl);  hold(ax1, 'on');   ax2 = nexttile(tl);  hold(ax2, 'on');
for i = 1:numel(r.cases)
    k = r.cases(i);
    plot(ax1, r.w, db(abs(k.L)), sty{i}, 'Color', col(i,:), 'LineWidth', 1.1);
    plot(ax2, r.w, unwrap(angle(k.L))*180/pi, sty{i}, 'Color', col(i,:), 'LineWidth', 1.1);
end
set([ax1 ax2], 'XScale', 'log', 'XLim', [0.01 100]);   grid(ax1, 'on');   grid(ax2, 'on');
yline(ax1, 0, 'k');   xline(ax1, 4, 'k:', '4 rad/s (p. 33)');   yline(ax2, -180, 'k');
ylabel(ax1, '|L| [dB]');   ylabel(ax2, 'phase [deg]');   xlabel(ax2, '\omega [rad/s]');   legend(ax1, leg, 'Location', 'southwest');
title(tl, ['Loop gain L = P C : ' strrep(r.name, '_', '\_')]);
end

function h = figNyquist(r, opt)
h = figure('Name', ['freq: Nyquist ' r.name], 'Position', [120 120 800 750]);   ax = axes(h);   hold(ax, 'on');
[col, sty, leg] = styles(r.cases);   p = gobjects(numel(r.cases), 1);
for i = 1:numel(r.cases)
    L = r.cases(i).L;
    p(i) = plot(ax, real(L), imag(L), sty{i}, 'Color', col(i,:), 'LineWidth', 1.2);
end
decorateNyquist(ax, opt.mu_req);
legend(ax, p, leg, 'Location', 'northeast');
title(ax, sprintf('Nyquist of L (positive frequencies), %s,  worst \\mu = %.3f', strrep(r.name,'_','\_'), min([r.cases.mu])));
end

function decorateNyquist(ax, mu)
th = linspace(0, 2*pi, 300);
plot(ax, -1 + mu*cos(th), mu*sin(th), 'k--', 'HandleVisibility', 'off');
plot(ax, cos(th), sin(th), 'k:', 'HandleVisibility', 'off');
plot(ax, -1, 0, 'k+', 'MarkerSize', 12, 'LineWidth', 2, 'HandleVisibility', 'off');
axis(ax, 'equal');   xlim(ax, [-3 1.5]);   ylim(ax, [-2.5 1.5]);   grid(ax, 'on');   xlabel(ax, 'Re L');   ylabel(ax, 'Im L');
text(ax, -1, mu + 0.08, sprintf('|1+L| = %.1f', mu), 'HorizontalAlignment', 'center');
end

function h = figSens(r, opt)
h = figure('Name', ['freq: sensitivity ' r.name], 'Position', [150 150 900 700]);   tl = tiledlayout(h, 2, 1);
[col, sty, leg] = styles(r.cases);   lab = {'|S|  load and model error -> speed', '|T|  reference and noise -> speed'};
for j = 1:2
    ax = nexttile(tl);   hold(ax, 'on');
    for i = 1:numel(r.cases)
        if j == 1, G = r.cases(i).S; else, G = r.cases(i).T; end
        plot(ax, r.w, db(abs(G)), sty{i}, 'Color', col(i,:), 'LineWidth', 1.1);
    end
    set(ax, 'XScale', 'log', 'XLim', [0.01 300]);   ylim(ax, [-50 15]);   grid(ax, 'on');   ylabel(ax, 'dB');   title(ax, lab{j});
    if j == 1, yline(ax, db(1/opt.mu_req), 'k--', sprintf('max |S| = %.1f', 1/opt.mu_req));  legend(ax, leg, 'Location', 'southeast'); end
end
xlabel(ax, '\omega [rad/s]');   title(tl, strrep(r.name, '_', '\_'));
end

function h = figNoise(E, R, Ts)
h = figure('Name', 'freq: noise path', 'Position', [180 180 900 850]);   tl = tiledlayout(h, 3, 1);
n = E.noise(:);   N = numel(n);   Y = fft(n);   m = floor(N/2);
fw = 2*pi*(1:m)'/(N*Ts);   amp = 2*abs(Y(2:m+1))/N;
ax = nexttile(tl);   loglog(ax, fw, movmean(amp, 25), 'k');   grid(ax, 'on');   xlim(ax, [0.1 3000]);
ylabel(ax, 'amplitude [rad/s]');   title(ax, 'speed noise recorded on the bench (studentId\_0002, minus 0.2 s moving average)');
lab = {'|C S| noise -> throttle [%/(rad/s)]', '|C S| noise -> ignition [degCA/(rad/s)]'};
for j = 1:2
    ax = nexttile(tl);   hold(ax, 'on');
    for f = 1:numel(R)
        k = R(f).cmp;   if j == 1, G = k.CSth; else, G = k.CSig; end
        plot(ax, R(f).w, db(abs(G)), 'LineWidth', 1.2);
    end
    set(ax, 'XScale', 'log', 'XLim', [0.1 3000]);   grid(ax, 'on');   ylabel(ax, 'dB');   title(ax, lab{j});
    if j == 1, legend(ax, strrep({R.name}, '_', '\_'), 'Location', 'southwest'); end
end
xlabel(ax, '\omega [rad/s]');   title(tl, sprintf('Noise path at %g rad/s, %g W', R(1).cmp.speed, R(1).cmp.load));
end

function h = figCompare(R, opt)
h = figure('Name', 'freq: comparison', 'Position', [210 100 1300 850]);   tl = tiledlayout(h, 2, 3);
names = strrep({R.name}, '_', '\_');
panels = {'|L| [dB]', @(k) k.L, [0.01 100]; 'Nyquist of L', @(k) k.L, []; '|S| [dB]', @(k) k.S, [0.01 100]; ...
          '|T| [dB]', @(k) k.T, [0.01 100]; '|C S| throttle [dB]', @(k) k.CSth, [0.01 3000]; '|C S| ignition [dB]', @(k) k.CSig, [0.01 3000]};
for j = 1:6
    ax = nexttile(tl);   hold(ax, 'on');   p = gobjects(numel(R),1);
    for f = 1:numel(R)
        G = panels{j,2}(R(f).cmp);
        if j == 2, p(f) = plot(ax, real(G), imag(G), 'LineWidth', 1.2); else, p(f) = plot(ax, R(f).w, db(abs(G)), 'LineWidth', 1.2); end
    end
    if j == 2
        decorateNyquist(ax, opt.mu_req);
    else
        set(ax, 'XScale', 'log', 'XLim', panels{j,3});   grid(ax, 'on');   xlabel(ax, '\omega [rad/s]');
        if j == 1, yline(ax, 0, 'k');  xline(ax, 4, 'k:'); end
        if j == 3, yline(ax, db(1/opt.mu_req), 'k--');  ylim(ax, [-50 15]); end
        if j == 4, ylim(ax, [-60 15]); end
    end
    title(ax, panels{j,1});
    if j == 1, legend(ax, p, names, 'Location', 'southwest'); end
end
title(tl, sprintf('Comparison at %g rad/s, load %g W', R(1).cmp.speed, R(1).cmp.load));
end

function [col, sty, leg] = styles(K)
% colour = speed, solid = load off, dashed = load on
sp = unique([K.speed]);   base = lines(numel(sp));
for i = 1:numel(K)
    col(i,:) = base(sp == K(i).speed, :); %#ok<AGROW>
    if K(i).load > 0, sty{i} = '--'; else, sty{i} = '-'; end %#ok<AGROW>
    leg{i} = sprintf('%g rad/s, %g W', K(i).speed, K(i).load); %#ok<AGROW>
end
end

function y = db(x), y = 20*log10(max(x, 1e-12)); end

function s = flag(bad), if bad, s = '   <-- fails'; else, s = ''; end, end

% =====================================================================================================================
function E = getEnv()
S  = load('LinModels_bench.mat');   Lm = load('LinModel_bench.mat');
E.ident = S.ident;
E.amb   = struct('theta_a',Lm.theta_a_nom, 'p_a',Lm.p_a_nom, 'theta_m',Lm.theta_m_nom, 'p_e',Lm.p_e_nom);
E.k     = getConstants();
q  = load(fullfile(fileparts(which('main')), '..', '..', 'ISCSData', 'studentId_0002.mat')).meas;
wq = q.omega_e.signals.values(:);   E.noise = wq - movmean(wq, 200);
end

function k = getConstants()
% runs main.m inside this function, so its 'clear' does not touch the caller's workspace
main
k = constants;
end

function [c, name] = loadController(file)
if ~isfile(file) && isfile(which(file)), file = which(file); end
if ~isfile(file)
    hit = dir(fullfile(fileparts(fileparts(mfilename('fullpath'))), '**', file));
    hit = hit(~contains({hit.folder}, '_Archive'));
    if numel(hit) ~= 1, error('controller file "%s": found %d times below M3 Controller; give the full path.', file, numel(hit)); end
    file = fullfile(hit.folder, hit.name);
end
c = load(file);
need = {'ISCS_Ad','ISCS_Bd','ISCS_Cd','ISCS_Dd','ISCS_Tu','ISCS_Ty'};
miss = need(~isfield(c, need));
if ~isempty(miss), error('%s: missing %s', file, strjoin(miss, ', ')); end
[~, name] = fileparts(file);
end
