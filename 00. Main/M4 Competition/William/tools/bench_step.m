function [st, Y] = bench_step(st, n, ref, loadCmd, PlExt)
%BENCH_STEP  Step-by-step version of simcl.m (calibrated engine + ECU, 1 ms) for the live window, plus a load model of the bench.
%   st = bench_step(c, F, amb, opt)         initialise (c = controller struct, F = data/calibration.mat, amb = [theta_a p_a theta_m p_e])
%   [st, Y] = bench_step(st, n, ref, loadCmd)   advance n steps of 1 ms with reference ref [rad/s] and load switch loadCmd (0/1).
%   Y columns: [w  w_meas  ua  du  pm  Te  Tl  Pl]   (rad/s, rad/s, %, degCA, Pa, Nm, Nm, W)
%
%   Plant and ECU: identical equations to simcl.m (one speed sample per revolution, 1-sample actuator delay, throttle 0-7.5 %,
%   ignition -50..0 degCA, ignition delay 1/5 rev + par(7) rev, calibrated parameters F.par).
%   Noise: same statistics as noisegen.m (F.nzp), but drawn online each time the crank completes a revolution.
%   Load (fitted on 24 switch-on events of the bench recordings, data/load_events.mat):
%     dead time 0.08 s on the switch, then first order towards Pss(w) with time constant tau(w):
%       w >= 100 rad/s: tau 0.11 s, Pss 1160 W;   w ~ 77 rad/s: tau ~1.0 s, Pss ~960 W;   linear in between, held constant outside.
%     Switch-off: power drops with tau 0.05 s.  Below 75 rad/s there is no data: held at the 75 rad/s values (assumption).
if isfield(st, 'ISCS_Ad')                                   % initialisation call: bench_step(c, F, amb, opt)
    if nargin < 4, loadCmd = struct(); end
    st = init(st, n, ref, loadCmd);   Y = [];   return
end
P = st.P;   dt = 1e-3;   Y = zeros(n, 8);
if isscalar(ref), ref = ref + zeros(n,1); end
if isscalar(loadCmd), loadCmd = loadCmd + zeros(n,1); end
if nargin == 5                                              % recorded load power given: bypass the load model (for checks)
    for j = 1:n, [st, Y(j,:)] = step1(st, ref(j), PlExt(j)); end
    return
end
for j = 1:n
    % ---- load power (bench generator model)
    st.lb(st.il) = loadCmd(j);   st.il = mod(st.il, numel(st.lb)) + 1;   on = st.lb(st.il);   % dead-time buffer
    if on
        tau = interp1(P.lw, P.ltau, min(max(st.v, P.lw(1)), P.lw(end)));   Pss = interp1(P.lw, P.lP, min(max(st.v, P.lw(1)), P.lw(end)));
    else
        tau = 0.05;   Pss = 0;
    end
    st.Pl = st.Pl + dt/tau*(Pss - st.Pl);
    % ---- one step of simcl
    [st, y] = step1(st, ref(j), st.Pl);
    Y(j,:) = y;
end
end

% ------------------------------------------------------------------------------------------------------------------------------
function st = init(c, F, amb, opt)
if nargin < 4, opt = struct(); end
P = struct();
P.dt = 1e-3;   P.NB = 1024;
P.par = F.par;   if isfield(opt, 'par'), P.par = opt.par; end
P.k = F.G.kv;   P.id = F.G.idv;   P.amb = amb;   P.nz = F.nzp;   if isfield(opt, 'noise') && ~opt.noise, P.nz = 0*F.nzp; end
P.lw = [75 77 100 250];   P.ltau = [1.0 1.0 0.11 0.11];   P.lP = [960 960 1160 1160];
P.Tu = c.ISCS_Tu;   P.Ty = c.ISCS_Ty;   P.Ad = c.ISCS_Ad;   P.Bd = c.ISCS_Bd;   P.Cd = c.ISCS_Cd;   P.Dd = c.ISCS_Dd;
seed = 1;   if isfield(opt, 'seed'), seed = opt.seed; end
st = struct('P', P);   st.rs = RandStream('mt19937ar', 'Seed', seed);
k = P.k;   id = P.id;   R = k(1);   Vd = k(2);   Vc = k(3);   s0 = k(4);   kap = k(5);
thM = amb(3);   pe = amb(4);   fr = 1/(1 + 1/s0);
w0 = P.Ty;   if isfield(opt, 'w0'), w0 = opt.w0; end
st.v = w0;   st.pm = 3e4;   st.x = zeros(12,1);   st.uo = [P.Tu(1,1); P.Tu(2,2)];
lp = (Vc+Vd)/Vd - Vc/Vd*(pe/st.pm)^(1/kap);
st.Qb = zeros(P.NB,1) + 0.5*st.pm/(R*thM)*lp*(id(3)+id(4)*st.v)*Vd/(2*pi)*fr;   st.Db = zeros(P.NB,1) + P.Tu(2,2);   st.ib = 0;
st.ang = 0;   st.ta = 0;   st.whold = st.v;   st.wm = st.v;   st.du = P.Tu(2,2);
st.Pl = 0;   st.lb = zeros(80,1);   st.il = 1;            % 0.08 s dead time on the load switch
st.ntq = 0;   st.nme = 0;   st.nig = 0;   st.xtq = 0;   st.revang = 0;   st.pre = true;
st.a = exp(-1/max(P.nz(4), 1e-3));
st = drawNoise(st);
for j = 1:8000, st = step1(st, w0, 0); end               % settle at the nominal point without load (as simcl's 8 s pre-run)
st.pre = false;
end

function st = drawNoise(st)
nz = st.P.nz;
st.xtq = st.a*st.xtq + sqrt(1 - st.a^2)*randn(st.rs);   st.ntq = nz(1)*st.xtq;
st.nme = nz(2)*randn(st.rs);   st.nig = nz(3)*randn(st.rs);
end

function [st, y] = step1(st, ref, Pl)
% one 1 ms step, same equations as simcl.m
P = st.P;   dt = P.dt;   NB = P.NB;   par = P.par;   k = P.k;   id = P.id;
beta0 = par(1);   es = par(2);   lf = par(3);   kz = k(10)*par(4);   Th = par(5);   Vm = par(6);   nrev = par(7);   fs = par(8);
R = k(1);   Vd = k(2);   Vc = k(3);   s0 = k(4);   kap = k(5);   Hl = k(7);   etag = k(9);
a0 = id(1);   a1 = id(2);   g0 = id(3);   g1 = id(4);   e0 = id(5);   e1 = id(6);
thA = P.amb(1);   pa = P.amb(2);   thM = P.amb(3);   pe = P.amb(4);   fr = 1/(1 + 1/s0);
v = st.v;   pm = st.pm;
st.ang = st.ang + v*dt;   st.ta = st.ta + dt;
if st.ang >= 2*pi, st.whold = st.ang/st.ta;   st.ang = 0;   st.ta = 0;   st = drawNoise(st); end   % one speed sample and new noise per revolution
e = (ref - st.wm)/P.Ty;
st.wm = st.whold + st.nme;
yc = P.Cd*st.x + P.Dd*e;   st.x = P.Ad*st.x + P.Bd*e;
ucmd = [P.Tu(1,1)*(yc(1)+1); P.Tu(2,2)*(yc(2)+1)];
ua = min(7.5, max(0, st.uo(1)));   du = min(0, max(-50, st.uo(2)));
st.uo = ucmd;
r = pm/pa;
if r < 0.5, psi = 1/sqrt(2); else, psi = sqrt(max(2*r*(1-r), 0)); end
ma = (a0 + a1*ua)*pa/sqrt(R*thA)*psi;
lp = (Vc+Vd)/Vd - Vc/Vd*(pe/pm)^(1/kap);
mb = 0.5*pm/(R*thM)*lp*(g0 + g1*v)*Vd*v/(2*pi)*fr;
st.ib = st.ib + 1;   if st.ib > NB, st.ib = 1; end
st.Qb(st.ib) = mb/v;   st.Db(st.ib) = du;
nq = min(NB-1, round(2*pi/v/dt));   nd = min(NB-1, round((2*pi/(5*v) + nrev*2*pi/v)/dt));
iq = st.ib - nq;   if iq < 1, iq = iq + NB; end
id2 = st.ib - nd;   if id2 < 1, id2 = id2 + NB; end
dud = min(0, st.Db(id2) + st.nig);
ez = 1 - kz*dud^2;
Te = es*(e0 + e1*v)*ez*Hl*st.Qb(iq)/s0 - (beta0 + fs*(v - 120)) - (pe - pm)*Vd/(4*pi);
Tl = lf*Pl/(v*etag);   if st.pre, Tl = 0; end
Tl = Tl + st.ntq;
v = v + dt*(Te - Tl)/Th;   v = min(500, max(20, v));
pm = pm + dt*R*thM/Vm*(ma - mb);   pm = min(pa, max(5e3, pm));
st.v = v;   st.pm = pm;
y = [v, st.wm, min(7.5, max(0, ucmd(1))), du, pm, Te, Tl, Pl];
end
