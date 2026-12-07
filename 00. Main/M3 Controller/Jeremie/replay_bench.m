function R = replay_bench(opt)
%REPLAY_BENCH  Replays the test-bench runs of 2026-11-30 in a Simulink bench model and compares with the measurements.
%
%   replay_bench                       all 5 runs in Bench_ISCS (William's model: speed sensor + ECU limits)
%   replay_bench(model="Bench_ISCS_Jeremie")   same with another bench model (must have the same interface as Bench_ISCS)
%   replay_bench(runs=[11 14], plot=false)     some runs only, no figures
%   R = replay_bench(...)              returns measured and simulated signals and the comparison numbers
%
%   Each run is simulated with EXACTLY what the bench recorded: reference omega_e_desired, load power P_l (negative values
%   clipped to 0), load switch u_l, ambient p_a, T_a, T_m, p_e, initial speed and manifold pressure, and the controller file
%   that was flashed (results3011/controllerX.mat, mapping from results3011/run_info.m: 0010 = 9, 0011 = 2, 0012 = 8,
%   0013 = 12, 0014 = 3). The recorded bench noise (studentId_0002) is added to the speed measurement unless noise=false.
%
%   Printed per run: stall (time), and in fixed segments of the profile the dominant oscillation frequency [rad/s] and the
%   peak-to-peak speed [rad/s] (2-98 percentile), measured vs simulated. Step 1 of the plan: the current model is
%   expected NOT to reproduce the oscillations and stalls; this script makes the gap visible and measurable.
arguments
    opt.runs  (1,:) double = [10 11 12 13 14]
    opt.model (1,1) string = "Bench_ISCS"
    opt.noise (1,1) logical = true
    opt.plot  (1,1) logical = true
    opt.du_min (1,1) double = -50          % ECU ignition limit seen in the logs
    opt.load  (1,1) string {mustBeMember(opt.load, ["ideal","measured"])} = "ideal"
    opt.P_on  (1,1) double = 1150          % W, "ideal" load: measured median power with the load on
    opt.t_rise (1,1) double = 0.4          % s, "ideal" load: rise time 0 -> P_on (measured 0.4-0.45 s)
    opt.T_cap (1,1) double = Inf           % s, simulate at most this long (Inf = the whole recording)
    opt.xd_meas (1,1) double = 0           % ms, extra delay of the speed measurement   (Bench_ISCS_Jeremie only)
    opt.xd_thr  (1,1) double = 0           % ms, extra pure delay of the throttle      (Bench_ISCS_Jeremie only)
    opt.tau_thr (1,1) double = 0           % s,  first-order lag of the throttle       (Bench_ISCS_Jeremie only)
    opt.xd_ign  (1,1) double = 0           % ms, extra delay of the ignition           (Bench_ISCS_Jeremie only)
    opt.nrev_ign (1,1) double = 0          % crank revolutions of extra ignition delay  (Bench_ISCS_Jeremie only)
    opt.kz_scale    (1,1) double = 1       % multiplies constants.k_zeta (ignition efficiency curvature)
    opt.vm_scale    (1,1) double = 1       % multiplies ident.Vm (intake manifold volume)
    opt.theta_scale (1,1) double = 1       % multiplies ident.Theta_e (engine inertia)
    opt.sigma_ign   (1,1) double = 0       % degCA, std of a random ignition-equivalent torque scatter, new value every combustion
                                           % (Bench_ISCS_Jeremie only; same random sequence for every run and configuration)
    opt.ctrl  (1,1) string = ""            % controller file to fly on every run instead of the one flashed on 30.11
    opt.seed  (1,1) double = 1             % random seed of the combustion scatter (sigma_ign)
    opt.ign_dyn (1,1) double = 1           % hybrid ignition gain on fast changes (Bench_ISCS_Jeremie only; use with kz_scale=1)
    opt.ign_tlp (1,1) double = 2           % s, time constant separating 'static' from 'fast' for ign_dyn
    opt.quiet (1,1) logical = false
end
here = fileparts(mfilename('fullpath'));   m3 = fileparts(here);   main0 = fileparts(m3);
pd = fullfile(main0, {'M1 Model','M2 Identification','M3 Controller','M4 Competition'});
pd = [pd, fullfile(pd,'functions'), fullfile(pd,'models'), fullfile(pd,'_Models'), fullfile(pd,'_Testing')];
addpath(strjoin(pd(isfolder(pd)), pathsep), here);
res = fullfile(m3, 'TestBench_3011', 'results3011');

runList  = [10 11 12 13 14];   ctrlList = [9 2 8 12 3];   nameList = ["L9","c2","F (8)","L12","G (3)"];
segs = [1 9.5; 11 19.5; 21 29.5; 71 89.5; 111 119.5];
segName = ["105 no load","105 load","105 no load (b)","84","125"];

m = getMain();
S = load(fullfile(fileparts(mfilename('fullpath')), 'LinModels_bench_jeremie.mat'));   M = S.M;
q  = load(fullfile(fileparts(which('main')), '..', '..', 'ISCSData', 'studentId_0002.mat')).meas;
wq = q.omega_e.signals.values(:);

R = struct([]);
for ir = 1:numel(opt.runs)
    run = opt.runs(ir);   k = find(runList == run);
    if isempty(k), error('Unknown run %d (use 10-14).', run); end
    if strlength(opt.ctrl) > 0, c = load(opt.ctrl); else, c = load(fullfile(res, sprintf('controller%d.mat', ctrlList(k)))); end
    me = load(fullfile(res, sprintf('ctrltest_%04d.mat', run))).meas;
    t  = me.time(:);   N = numel(t);   T_end = min(t(end), opt.T_cap);
    g  = @(f) double(me.(f).signals.values(:));

    % ---- inputs exactly as recorded -------------------------------------------------------------------------------
    data = m.data;   data.meas = me;                    % the complete recorded struct (the plant reads several of its fields)
    if opt.load == "measured"
        data.meas.P_l.signals.values = max(g("P_l"), 0);   % electrical load power, negative readings clipped to 0
    else
        ulr = g("u_l") > 0.5;   Pl = zeros(N,1);   step = opt.P_on*1e-3/opt.t_rise;
        for i = 2:N, Pl(i) = min(opt.P_on, Pl(i-1) + step)*ulr(i); end       % linear rise when on, instant drop when off
        data.meas.P_l.signals.values = Pl;
    end
    wref = g("omega_e_desired");
    noise = zeros(N,1);
    if opt.noise, nq = min(N, numel(wq)); noise(1:nq) = wq(1:nq) - movmean(wq(1:nq), 200); end

    % ---- initial state from the recording; fuel-path state from the nearest stored operating point -----------------
    init = m.init;
    sameDu = find([M.delta_u_nom] == c.ISCS_Tu(2,2));   if isempty(sameDu), sameDu = 1:numel(M); end
    [~, j] = min(abs([M(sameDu).omega_e_nom] - c.ISCS_Ty));   kk = sameDu(j);
    w_meas = g("omega_e");   pm_meas = g("p_m");
    init.omega_e0 = w_meas(1);   init.p_m0 = pm_meas(1);   init.du_init = c.ISCS_Tu(2,2);   init.q_init = M(kk).Q_nom;
    simcfg = m.simcfg;   simcfg.omega_meas = 0;

    % combustion scatter: one random value per crank revolution (one combustion per revolution, 2 cylinders), held
    rng(opt.seed);   ign_noise = zeros(N,1);
    if opt.sigma_ign > 0
        ang = cumsum(max(w_meas, 30))*1e-3;   rev = floor(ang/(2*pi));   v = opt.sigma_ign*randn(max(rev)+1, 1);
        ign_noise = v(rev+1);
    end
    idn = S.ident;   idn.Vm = idn.Vm*opt.vm_scale;   idn.Theta_e = idn.Theta_e*opt.theta_scale;
    cst = m.constants;   cst.k_zeta = cst.k_zeta*opt.kz_scale;
    V = struct('data',data, 'init',init, 'ident',idn, 'constants',cst, 'limits',m.limits, 'simcfg',simcfg, ...
               'ISCS_Ad',c.ISCS_Ad, 'ISCS_Bd',c.ISCS_Bd, 'ISCS_Cd',c.ISCS_Cd, 'ISCS_Dd',c.ISCS_Dd, 'ISCS_Tu',c.ISCS_Tu, 'ISCS_Ty',c.ISCS_Ty, ...
               'Ts',1e-3, 'T_end',T_end, 'ref_ts',timeseries(wref,t), 'noise_ts',timeseries(noise,t), 'du_min',opt.du_min, ...
               'ign_noise_ts',timeseries(ign_noise,t), 'xd_meas',round(opt.xd_meas), 'xd_thr',round(opt.xd_thr), 'tau_thr',opt.tau_thr, 'xd_ign',round(opt.xd_ign), 'nrev_ign',opt.nrev_ign, 'ign_dyn',opt.ign_dyn, 'ign_tlp',opt.ign_tlp);
    fn = fieldnames(V);   for i = 1:numel(fn), assignin('base', fn{i}, V.(fn{i})); end
    out = sim(char(opt.model));

    ts = out.omega_out.Time;   ws = out.omega_out.Data(:);
    u  = squeeze(out.u_out.Data);   if size(u,1) == 2, u = u.'; end
    uas = interp1(out.u_out.Time, u(:,1), ts);   dus = interp1(out.u_out.Time, u(:,2), ts);

    % ---- comparison -------------------------------------------------------------------------------------------------
    r.run = run;   r.controller = ctrlList(k);   r.name = nameList(k);
    r.P_sim = data.meas.P_l.signals.values;   r.t_meas = t;   r.w_meas = w_meas;   r.ua_meas = g("u_alpha");   r.du_meas = g("du_ign");   r.wref = wref;   r.P_l = g("P_l");
    r.t_sim = ts;   r.w_sim = ws;   r.ua_sim = uas;   r.du_sim = dus;
    r.stall_meas = firstBelow(t, w_meas, 50);   r.stall_sim = firstBelow(ts, ws, 50);
    ke = ts >= 15 & ts <= T_end;   wr_s = interp1(t, wref, ts, 'previous');   kmax = 1/(1 - 2.3345e-4*c.ISCS_Tu(2,2)^2);
    r.J_track = trapz(ts(ke), 0.2*kmax^2.5*abs(ws(ke) - wr_s(ke)));   r.J_act = sum(abs(diff(uas(ke))));   r.J = r.J_track + r.J_act;
    r.w_min = min(ws(ts > 1));
    r.seg = table();
    for s = 1:size(segs,1)
        [fm, am] = oscil(t, w_meas, segs(s,:));   [fs, as] = oscil(ts, ws, segs(s,:));
        r.seg = [r.seg; table(segName(s), fm, am, fs, as, 'VariableNames', {'segment','f_meas','p2p_meas','f_sim','p2p_sim'})]; %#ok<AGROW>
    end
    R = [R, r]; %#ok<AGROW>

    if opt.quiet, continue, end
    fprintf('\n=== run %04d, controller %d (%s), model %s ===\n', run, r.controller, r.name, opt.model);
    fprintf('stall: measured %s | simulated %s | simulated min speed %.1f rad/s, cost J (from 15 s) %.0f = tracking %.0f + throttle %.0f\n', ...
            tstr(r.stall_meas), tstr(r.stall_sim), r.w_min, r.J, r.J_track, r.J_act);
    fprintf('%-18s %22s %22s\n', 'segment', 'measured f / p2p', 'simulated f / p2p');
    for s = 1:height(r.seg)
        if isnan(r.seg.p2p_meas(s)) && isnan(r.seg.p2p_sim(s)), continue, end
        fprintf('%-18s %10.1f rad/s %5.0f   %10.1f rad/s %5.0f\n', r.seg.segment(s), r.seg.f_meas(s), r.seg.p2p_meas(s), r.seg.f_sim(s), r.seg.p2p_sim(s));
    end

    if opt.plot
        figure('Name', sprintf('replay %04d - controller %d (%s) - %s', run, r.controller, r.name, opt.model));   clf
        subplot(3,1,1);  plot(t, wref, 'k--', t, w_meas, 'b', ts, ws, 'r');  grid on;  ylabel('\omega_e [rad/s]');
        title(sprintf('run %04d, controller %d (%s), model %s', run, r.controller, r.name, strrep(opt.model,'_','\_')));
        yyaxis right;  plot(t, r.P_l, 'Color', [0.7 0.7 0.7]);  hold on;  plot(t, r.P_sim, 'm');  hold off;  ylabel('P_l [W]');  ylim([0 4000]);
        legend('reference','measured','simulated','P_l measured','P_l simulated','Location','best');
        subplot(3,1,2);  plot(t, r.ua_meas, 'b', ts, uas, 'r');  grid on;  ylabel('u_\alpha [%]');
        subplot(3,1,3);  plot(t, r.du_meas, 'b', ts, dus, 'r');  grid on;  ylabel('\Delta u_\zeta [degCA]');  xlabel('t [s]');
        ctag = "";  if strlength(opt.ctrl) > 0, [~, ctag] = fileparts(opt.ctrl); ctag = "_" + ctag; end
        save_fig_temp(gcf, sprintf('replay_%04d%s_kz%g_dyn%g', run, ctag, opt.kz_scale, opt.ign_dyn));
    end
end
if nargout == 0, clear R, end
end

% ---------------------------------------------------------------------------------------------------------------------
function [f, a] = oscil(t, w, seg)
% dominant oscillation frequency [rad/s] (0.3-10 Hz) and peak-to-peak (2-98 percentile) of the speed in a segment
k = t >= seg(1) & t < seg(2) & w > 30;
if nnz(k) < 4000, f = NaN; a = NaN; return, end
x = w(k);   tt = t(k);   x = x - polyval(polyfit(tt, x, 1), tt);
tu = (tt(1):1e-3:tt(end)).';   x = interp1(tt, x, tu);   n = numel(x);
hw = 0.5 - 0.5*cos(2*pi*(0:n-1).'/(n-1));   X = abs(fft(x .* hw));   fr = (0:n-1).'/(n*1e-3);   b = fr > 0.3 & fr < 10;
[~, i] = max(X .* b);   f = 2*pi*fr(i);
a = pct(w(k), 98) - pct(w(k), 2);
end

function p = pct(x, q)
% percentile without the Statistics Toolbox (linear interpolation between order statistics)
x = sort(x(:));   n = numel(x);   p = interp1(1:n, x, 1 + (n-1)*q/100);
end

function ts = firstBelow(t, w, lim)
i = find(w < lim & t > 1, 1);   if isempty(i), ts = NaN; else, ts = t(i); end
end

function s = tstr(x)
if isnan(x), s = 'none'; else, s = sprintf('at %.1f s', x); end
end

function m = getMain()
% runs main.m inside this function, so its 'clear' does not touch the caller's or the base workspace
main
m = struct('constants',constants, 'limits',limits, 'simcfg',simcfg, 'init',init, 'data',data);
end
