function r = replay_profile(c, P, opt)
%REPLAY_PROFILE  Simulates a controller (struct with ISCS_*) on a generated profile P (gen_profile) with Jeremie's bench model
%   (Bench_ISCS_Jeremie, read only): same plant, bench noise, speed sensor, ECU limits, combustion scatter as replay_bench, but the
%   reference and the load come from P instead of a recording.  Model options as in replay_bench / E.mdl:
%     kz (k_zeta factor), nrev (extra ignition revolutions), theta_scale (relative to the base file of replay_bench), vm_scale,
%     sigma (scatter degCA), seed (scatter and noise offset).   Defaults = the calibrated model E.mdl.
%   Result r: t, w, ua, du, wref, J, J_track, J_act (as the competition cost from 15 s), osc (rms of the speed minus its 1 s moving
%   mean, from 15 s, rad/s), rmse (speed error from 15 s), wmin (after 1 s), stall (first speed < 50 rad/s, NaN = none).
arguments
    c struct
    P struct
    opt.kz (1,1) double = 1.6
    opt.nrev (1,1) double = 1
    opt.theta_scale (1,1) double = 1
    opt.vm_scale (1,1) double = 0.77
    opt.sigma (1,1) double = 3
    opt.seed (1,1) double = 1
    opt.model (1,1) string = "Bench_ISCS_Jeremie"
end
persistent base
if isempty(base)
    m3 = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    base.m = getMain();
    base.S = load(fullfile(m3, 'Jeremie', 'LinModels_bench_jeremie.mat'));
    base.me = load(fullfile(m3, 'TestBench_3011', 'results3011', 'ctrltest_0013.mat')).meas;     % structure template (ambient signals)
    q = load(fullfile(fileparts(which('main')), '..', '..', 'ISCSData', 'studentId_0002.mat')).meas;
    wq = q.omega_e.signals.values(:);   base.noise = wq(1:min(numel(wq), 120001)) - movmean(wq(1:min(numel(wq), 120001)), 200);
end
m = base.m;   S = base.S;   M = S.M;
t  = double(base.me.time(:));   N = numel(t);                         % the plant also reads recorded signals: use the recording's time grid
P.wref = interp1(P.t, P.wref, t, 'previous', 'extrap');   P.Pl = interp1(P.t, P.Pl, t, 'previous', 'extrap');   P.t = t;   P.T = min(P.T, t(end));
data = m.data;   data.meas = base.me;   data.meas.P_l.signals.values = P.Pl;
noise = zeros(N,1);   nn = base.noise;   off = mod(opt.seed*7919, max(1, numel(nn) - N));   noise(1:min(N,numel(nn))) = nn(1:min(N,numel(nn)));
noise = circshift(noise, off);
init = m.init;
sameDu = find([M.delta_u_nom] == c.ISCS_Tu(2,2));   if isempty(sameDu), sameDu = 1:numel(M); end
[~, j] = min(abs([M(sameDu).omega_e_nom] - c.ISCS_Ty));   kk = sameDu(j);
pm0 = double(base.me.p_m.signals.values(1));
init.omega_e0 = P.wref(1);   init.p_m0 = pm0;   init.du_init = c.ISCS_Tu(2,2);   init.q_init = M(kk).Q_nom;
simcfg = m.simcfg;   simcfg.omega_meas = 0;
rng(opt.seed);   ign_noise = zeros(N,1);
if opt.sigma > 0
    ang = cumsum(max(P.wref, 30))*1e-3;   rev = floor(ang/(2*pi));   v = opt.sigma*randn(max(rev)+1, 1);   ign_noise = v(rev+1);
end
idn = S.ident;   idn.Vm = idn.Vm*opt.vm_scale;   idn.Theta_e = idn.Theta_e*opt.theta_scale;
cst = m.constants;   cst.k_zeta = cst.k_zeta*opt.kz;
V = struct('data',data, 'init',init, 'ident',idn, 'constants',cst, 'limits',m.limits, 'simcfg',simcfg, ...
           'ISCS_Ad',c.ISCS_Ad, 'ISCS_Bd',c.ISCS_Bd, 'ISCS_Cd',c.ISCS_Cd, 'ISCS_Dd',c.ISCS_Dd, 'ISCS_Tu',c.ISCS_Tu, 'ISCS_Ty',c.ISCS_Ty, ...
           'Ts',1e-3, 'T_end',P.T, 'ref_ts',timeseries(P.wref,t), 'noise_ts',timeseries(noise,t), 'du_min',-50, ...
           'ign_noise_ts',timeseries(ign_noise,t), 'xd_meas',0, 'xd_thr',0, 'tau_thr',0, 'xd_ign',0, 'nrev_ign',opt.nrev, 'ign_dyn',1, 'ign_tlp',2);
fn = fieldnames(V);   for i = 1:numel(fn), assignin('base', fn{i}, V.(fn{i})); end
out = sim(char(opt.model));
ts = out.omega_out.Time;   ws = out.omega_out.Data(:);
u  = squeeze(out.u_out.Data);   if size(u,1) == 2, u = u.'; end
ua = interp1(out.u_out.Time, u(:,1), ts);   du = interp1(out.u_out.Time, u(:,2), ts);
ke = ts >= 15;   wr = interp1(t, P.wref, ts, 'previous');   kmax = 1/(1 - 2.3345e-4*c.ISCS_Tu(2,2)^2);
r.t = ts;  r.w = ws;  r.ua = ua;  r.du = du;  r.wref = wr;  r.Pl = interp1(t, P.Pl, ts, 'previous');
r.J_track = trapz(ts(ke), 0.2*kmax^2.5*abs(ws(ke) - wr(ke)));   r.J_act = sum(abs(diff(ua(ke))));   r.J = r.J_track + r.J_act;
hp = ws - movmean(ws, 1000);   r.osc = sqrt(mean(hp(ke).^2));   r.rmse = sqrt(mean((ws(ke) - wr(ke)).^2));
r.wmin = min(ws(ts > 1));   i = find(ws < 50 & ts > 1, 1);   if isempty(i), r.stall = NaN; else, r.stall = ts(i); end
end

function m = getMain()
main
m = struct('constants',constants, 'limits',limits, 'simcfg',simcfg, 'init',init, 'data',data);
end
