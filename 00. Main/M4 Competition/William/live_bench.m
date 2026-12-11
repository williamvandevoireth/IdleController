function fig = live_bench(ctrlFile, opt)
%LIVE_BENCH  Interactive real-time test of a competition controller on the CALIBRATED bench model (same controls as live_test.m).
%
%   live_bench('../Best candidates/controller1.mat')
%   live_bench(file, rand_on=[4 12], rand_off=[4 12], window=40, seed=1, noise=true)
%
%   Differences to live_test.m (Bench_Live.slx, ParID model, instant 1200 W step, ignition limit -30):
%     plant + ECU   tools/bench_step.m = simcl.m step by step: parameters fitted in closed loop on the 07.12 bench runs
%                   (data/calibration.mat), one speed sample per revolution, 1-sample actuator delay, throttle 0-7.5 %, ignition -50..0
%     noise         per-revolution torque noise, combustion (ignition) scatter and speed noise (noisegen statistics, F.nzp)
%     load          generator model fitted on 24 recorded switch-on events: 0.08 s dead time, then
%                   >= 100 rad/s: ~1160 W with tau 0.11 s;  ~77 rad/s: ~960 W with tau ~1 s (power builds up slowly at low speed)
%   Check (07.12 runs replayed with the load model): lowest speed within 0.8-3.7 rad/s of the engine, J within 16 %.
%   Stall: the model holds the speed at >= 20 rad/s; below 50 rad/s the real engine would have stalled (marked in red, counted).
arguments
    ctrlFile
    opt.rand_on  (1,2) double = [4 12]
    opt.rand_off (1,2) double = [4 12]
    opt.window   (1,1) double = 40
    opt.seed     (1,1) double = 1
    opt.noise    (1,1) logical = true
end
here = fileparts(mfilename('fullpath'));   addpath(fullfile(here, 'tools'));
ctrlFile = char(ctrlFile);   if ~isfile(ctrlFile), ctrlFile = fullfile(here, ctrlFile); end
if ~isfile(ctrlFile), error('Controller file not found.'); end
c = load(ctrlFile);
need = {'ISCS_Ad',[12 12]; 'ISCS_Bd',[12 1]; 'ISCS_Cd',[2 12]; 'ISCS_Dd',[2 1]; 'ISCS_Tu',[2 2]; 'ISCS_Ty',[1 1]};
for i = 1:size(need,1)
    if ~isfield(c, need{i,1}) || ~isequal(size(c.(need{i,1})), need{i,2}), error('%s missing or not %s.', need{i,1}, mat2str(need{i,2})); end
end
F = load(fullfile(here, 'data', 'calibration.mat'));
m = load(fullfile(here, '..', '..', 'M3 Controller', 'Testbench_0712', 'ctrltest_0073.mat')).meas;   g = @(s) double(m.(s).signals.values(:));
amb = [mean(g('T_a')) mean(g('p_a')) mean(g('T_m')) mean(g('p_e'))];          % ambient values of the 07.12 session
w0 = min(max(round(c.ISCS_Ty), 70), 200);
sim = bench_step(c, F, amb, struct('seed', opt.seed, 'noise', opt.noise, 'w0', w0));
[~, ctrlName] = fileparts(ctrlFile);   [~, pdir] = fileparts(fileparts(ctrlFile));   ctrlName = [pdir '/' ctrlName];

%% signals: key, label, graph, colour, shown at start, column of bench_step output (0 = computed)
sig = { 'speed', 'speed \omega_e',              1, [0.85 0.10 0.10], true,  1
        'ref',   'reference',                   1, [0 0 0],          true,  0
        'wm',    'measured speed (with noise)', 1, [0.30 0.50 0.90], false, 2
        'err',   'speed error (ref - speed)',   1, [0.93 0.69 0.13], false, 0
        'ua',    'throttle u_\alpha [%]',       2, [0 0.45 0.74],    true,  3
        'du',    'ignition \Delta u_\zeta',     3, [0.47 0.67 0.19], true,  4
        'pm',    'manifold pressure p_m',       4, [0.49 0.18 0.56], false, 5
        'Te',    'engine torque T_e',           5, [0.85 0.33 0.10], false, 6
        'Tl',    'load torque T_l (incl. noise)', 5, [0.30 0.75 0.93], false, 7
        'Pl',    'load power P_l',              6, [0.5 0.5 0.5],    true,  8 };
axTitle = {'Speed [rad/s]', 'Throttle [%]', 'Ignition retardation [degCA]', 'Manifold pressure [kPa]', 'Torque [Nm]', 'Load power [W]'};
nS = size(sig,1);   nA = numel(axTitle);

%% window
st = struct('sim', sim, 'ref', w0, 'loadOn', 0, 'rand_on', opt.rand_on, 'rand_off', opt.rand_off, 'next', inf, 'win', opt.window, ...
            't', 0, 'sig', {sig}, 'stalls', 0, 'inStall', false, 'wmin', inf, 'J', 0, 'uprev', NaN, ...
            'km', (1/(1 - F.G.kv(10)*c.ISCS_Tu(2,2)^2))^2.5, 't0', []);
fig = uifigure('Name', ['live_bench: ' ctrlName], 'Position', [40 40 1200 720]);
G = uigridlayout(fig, [1 2]);   G.ColumnWidth = {310, '1x'};   G.Padding = [8 8 8 8];
L = uigridlayout(G, [7 1]);   L.RowHeight = {22, 40, 40, 26, '1x', 90, 34};   L.Padding = [2 2 2 2];   L.RowSpacing = 6;
st.refT = uilabel(L, 'Text', sprintf('Reference speed: %d rad/s', w0), 'FontWeight', 'bold');
st.refS = uislider(L, 'Limits', [70 200], 'Value', w0, 'MajorTicks', 70:30:190);
st.load = uibutton(L, 'state', 'Text', 'Load OFF (click to switch on)', 'FontSize', 14);
st.rnd  = uicheckbox(L, 'Text', sprintf('Random load (on %g-%g s, off %g-%g s)', opt.rand_on, opt.rand_off));
pn = uipanel(L, 'Title', 'Show in graphs');
pg = uigridlayout(pn, [nS 1]);   pg.RowHeight = repmat({20}, 1, nS);   pg.Padding = [6 2 2 2];   pg.RowSpacing = 1;
st.cb = gobjects(1, nS);
for i = 1:nS, st.cb(i) = uicheckbox(pg, 'Text', strrep(sig{i,2}, '\', ''), 'Value', sig{i,5}); end
st.info = uilabel(L, 'Text', 'starting ...', 'WordWrap', 'on', 'VerticalAlignment', 'top');
st.stop = uibutton(L, 'push', 'Text', 'Stop and close', 'BackgroundColor', [0.85 0.3 0.3], 'FontColor', 'w');
st.Rg = uigridlayout(G, [nA 1]);   st.Rg.RowSpacing = 4;   st.Rg.Padding = [2 2 2 2];
st.ax = gobjects(1, nA);
for a = 1:nA
    st.ax(a) = uiaxes(st.Rg);   grid(st.ax(a), 'on');   title(st.ax(a), axTitle{a}, 'FontSize', 10);   st.ax(a).FontSize = 9;
end
xlabel(st.ax(nA), 't [s]');
title(st.ax(1), [axTitle{1} '  -  ' strrep(ctrlName, '_', '\_') '  (calibrated bench model)'], 'FontSize', 10);
st.ln = gobjects(1, nS);
for i = 1:nS
    st.ln(i) = animatedline(st.ax(sig{i,3}), 'Color', sig{i,4}, 'DisplayName', sig{i,2}, 'LineWidth', 1.2, 'MaximumNumPoints', 20000);
end
st.stallLn = animatedline(st.ax(1), 'Color', 'r', 'LineStyle', 'none', 'Marker', '.', 'MarkerSize', 10, 'DisplayName', 'stall (< 50 rad/s)', 'MaximumNumPoints', 20000);
for a = [1 5], legend(st.ax(a), 'Location', 'northeast', 'FontSize', 8, 'Box', 'off'); end
fig.UserData = st;
updateLayout(fig);
st = fig.UserData;
st.refS.ValueChangingFcn = @(~, ev) onRef(fig, ev.Value);   st.refS.ValueChangedFcn = @(s, ~) onRef(fig, s.Value);
st.load.ValueChangedFcn  = @(b, ~) onLoad(fig, b.Value);
st.rnd.ValueChangedFcn   = @(~, ~) onRandom(fig);
for i = 1:nS, st.cb(i).ValueChangedFcn = @(~, ~) updateLayout(fig); end
st.stop.ButtonPushedFcn  = @(~, ~) closePanel(fig);
fig.CloseRequestFcn      = @(~, ~) closePanel(fig);
tm = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.05, 'BusyMode', 'drop', 'TimerFcn', @(tmr, ~) onTick(fig, tmr));
st.timer = tm;   st.t0 = tic;   fig.UserData = st;
start(tm);
if nargout == 0, clear fig, end
end

% ------------------------------------------------------------------------------------------------------------------------------
function updateLayout(fig)
ud = fig.UserData;   nA = numel(ud.ax);   h = cell(1, nA);
for a = 1:nA
    idx = find([ud.sig{:,3}] == a);   on = any(arrayfun(@(i) ud.cb(i).Value, idx));
    if on, if a == 1, h{a} = '2x'; else, h{a} = '1x'; end, else, h{a} = 0; end
    ud.ax(a).Visible = on;   set(ud.ax(a).Children, 'Visible', on);
    if ~isempty(ud.ax(a).Legend), ud.ax(a).Legend.Visible = on; end
end
for i = 1:size(ud.sig,1)
    if ud.cb(i).Value, ud.ln(i).Visible = 'on'; else, ud.ln(i).Visible = 'off'; end
end
ud.stallLn.Visible = 'on';   ud.Rg.RowHeight = h;   fig.UserData = ud;
end

function onRef(fig, v)
if ~isvalid(fig), return, end
ud = fig.UserData;   ud.ref = round(v);   ud.refT.Text = sprintf('Reference speed: %d rad/s', ud.ref);   fig.UserData = ud;
end

function onLoad(fig, on)
ud = fig.UserData;   ud.loadOn = double(on);
if on, ud.load.Text = 'Load ON (click to switch off)'; else, ud.load.Text = 'Load OFF (click to switch on)'; end
fig.UserData = ud;
end

function onRandom(fig)
ud = fig.UserData;
if ud.rnd.Value, ud.load.Enable = 'off';   ud.next = ud.t + 2 + 4*rand;
else, ud.load.Enable = 'on'; end
fig.UserData = ud;
end

function onTick(fig, tmr)
if ~isvalid(fig), stop(tmr); delete(tmr); return, end
ud = fig.UserData;
n = min(300, round(1000*toc(ud.t0)) - round(1000*ud.t));      % real-time pacing (at most 0.3 s per tick if MATLAB lags)
if n <= 0, return, end
if ud.rnd.Value && ud.t >= ud.next
    on = ~ud.load.Value;   ud.load.Value = on;   fig.UserData = ud;   onLoad(fig, on);   ud = fig.UserData;
    d = ud.rand_on;   if ~on, d = ud.rand_off; end
    ud.next = ud.t + d(1) + (d(2) - d(1))*rand;
end
[ud.sim, Y] = bench_step(ud.sim, n, ud.ref, ud.loadOn);
tt = ud.t + (1:n)'*1e-3;   ud.t = tt(end);
% cost J as in the competition (tracking + throttle movement), running total
u = Y(:,3);   if isnan(ud.uprev), ud.uprev = u(1); end
ud.J = ud.J + sum(0.2*ud.km*abs(Y(:,1) - ud.ref))*1e-3 + sum(abs(diff([ud.uprev; u])));   ud.uprev = u(end);
% stall bookkeeping
low = Y(:,1) < 50;
if any(low) && ~ud.inStall, ud.stalls = ud.stalls + 1; end
ud.inStall = low(end);   ud.wmin = min(ud.wmin, min(Y(:,1)));
if any(low), addpoints(ud.stallLn, tt(low), Y(low,1)); end
% graphs (every 10th sample is enough for the eye)
k = 10:10:n;   if isempty(k), k = n; end
vals = zeros(numel(k), size(ud.sig,1));
for i = 1:size(ud.sig,1)
    switch ud.sig{i,1}
        case 'ref', vals(:,i) = ud.ref;
        case 'err', vals(:,i) = ud.ref - Y(k,1);
        case 'pm',  vals(:,i) = Y(k,5)/1000;
        otherwise,  vals(:,i) = Y(k, ud.sig{i,6});
    end
    addpoints(ud.ln(i), tt(k), vals(:,i));
end
x = [max(0, ud.t - ud.win), max(ud.t, ud.win)];
for a = 1:numel(ud.ax)
    if ud.ax(a).Visible ~= "on", continue, end
    xlim(ud.ax(a), x);
    ymin = inf;   ymax = -inf;
    for i = find([ud.sig{:,3}] == a)
        if ~ud.cb(i).Value, continue, end
        [px, py] = getpoints(ud.ln(i));   py = py(px >= x(1));
        if ~isempty(py), ymin = min(ymin, min(py));   ymax = max(ymax, max(py)); end
    end
    if isinf(ymin), continue, end
    lo = min(0, ymin);   hi = max(0, ymax);   pad = 0.08*max(hi - lo, 1e-3);
    if lo < 0, lo = lo - pad; end
    ylim(ud.ax(a), [lo, hi + pad]);
end
if Y(end,1) < 50, flag = '   *** STALL: speed below 50 rad/s ***'; else, flag = ''; end
onoff = 'off';   if ud.loadOn, onoff = 'ON'; end
ud.info.Text = sprintf(['t = %.0f s | reference %.0f | speed %.0f rad/s | throttle %.1f %% | ignition %.0f degCA | load %s (%.0f W)%s\n' ...
                        'cost J so far %.0f | lowest speed %.1f rad/s | stalls %d'], ...
                       ud.t, ud.ref, Y(end,1), Y(end,3), Y(end,4), onoff, Y(end,8), flag, ud.J, ud.wmin, ud.stalls);
if ud.stalls > 0, ud.info.FontColor = [0.8 0 0]; end
fig.UserData = ud;
end

function closePanel(fig)
if ~isvalid(fig), return, end
ud = fig.UserData;
try, stop(ud.timer); delete(ud.timer); catch, end
delete(fig);
end
