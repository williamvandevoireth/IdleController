function R = fastbench(C, Sc, E)
% Vectorized MATLAB copy of Bench_ISCS: every controller in C (struct array) against every scenario in Sc.
% Sc(j): wref, load (W, vector), noise, du_min ([] = per controller nominal), ident, lagd (samples), lagtau (s)
% E: constants k, ambient amb. Returns J, Jtr, Jact, wmin as [nC x nS]. Evaluated from 15 s.
nC = numel(C);  nS = numel(Sc);  M = nC*nS;  Ts = 1e-3;  k = E.k;  amb = E.amb;
N = min(numel(Sc(1).wref), Sc(1).nend);
[ic,is] = ndgrid(1:nC,1:nS);  ic = ic(:)';  is = is(:)';
A = zeros(12,12,M); B = zeros(12,M); Cc = zeros(2,12,M); D = zeros(2,M);
for m = 1:M
    c = C(ic(m));  A(:,:,m)=c.ISCS_Ad;  B(:,m)=c.ISCS_Bd;  Cc(:,:,m)=c.ISCS_Cd;  D(:,m)=c.ISCS_Dd;
end
Ty = arrayfun(@(c)c.ISCS_Ty, C);  Ty = Ty(ic);
uan = arrayfun(@(c)c.ISCS_Tu(1,1), C);  uan = uan(ic);
dun = arrayfun(@(c)c.ISCS_Tu(2,2), C);  dun = dun(ic);
f = @(n) arrayfun(@(s) s.ident.(n), Sc);
al0=f('alpha0'); al1=f('alpha1'); Vm=f('Vm'); g0=f('gamma0'); g1=f('gamma1'); e0=f('eta0'); e1=f('eta1'); b0=f('beta0'); Th=f('Theta_e');
al0=al0(is); al1=al1(is); Vm=Vm(is); g0=g0(is); g1=g1(is); e0=e0(is); e1=e1(is); b0=b0(is); Th=Th(is);
dmin = arrayfun(@(s) s.du_min, Sc);  dmin = dmin(is);
atnom = isnan(dmin);  dmin(atnom) = dun(atnom);
kz = arrayfun(@(s) s.kz, Sc);  kz = kz(is);
lagd = arrayfun(@(s) s.lagd, Sc);  lagd = lagd(is);
tau  = arrayfun(@(s) s.lagtau, Sc); tau = tau(is);  alag = exp(-Ts./max(tau,eps));  alag(tau==0) = 0;
WR = [Sc.wref];  PL = [Sc.load];  NZ = [Sc.noise];
if ~isfield(Sc,'ramp') || Sc(1).ramp, PL = ramp_load(PL); end
fr = 1/(1+1/(k.lambda*k.sigma0));  ca = amb.p_a/sqrt(k.R*amb.theta_a);
lp = @(pm) (k.Vc+k.Vd)/k.Vd - k.Vc/k.Vd*(amb.p_e./pm).^(1/k.kappa);
% initial equilibrium without load at each controller's nominal point (nominal parameters)
pm = zeros(1,M);  Q = zeros(1,M);
for i = 1:nC
    L0 = linplant(E.ident, k, amb, C(i).ISCS_Ty, C(i).ISCS_Tu(2,2), 0);
    pm(ic==i) = L0.pm;  Q(ic==i) = L0.Q;
end
om = Ty;  x = zeros(12,1,M);
omS = om;  ang = zeros(1,M);  tacc = zeros(1,M);              % speed sensor: mean of the last revolution, held
NB = 400;  Qb = repmat(Q,NB,1);  Zb = repmat(dun,NB,1);           % delay buffers
NL = 25;   Yb = repmat(uan,NL,1);  ulag = uan;
uprev = [uan; dun];  ua_old = uan;
Jtr = zeros(1,M);  Jact = zeros(1,M);  wmin = inf(1,M);  tstall = inf(1,M);
kmax = 1./(1-k.k_zeta*dun.^2);  wt = 0.2*kmax.^2.5;
col = (0:M-1)*NB;  colL = (0:M-1)*NL;
Av = A;  Bv = reshape(B,12,1,M);
for n = 1:N
    wr = WR(n,is);
    e = (wr - (omS + NZ(n,is)))./Ty;                         % noise after the sensor, as in Bench_ISCS.slx
    y = reshape(pagemtimes(Cc, x),2,M) + D.*e;
    x = pagemtimes(Av, x) + Bv.*reshape(e,1,1,M);
    % one sample delay -> denormalize -> limits
    ua = uprev(1,:);  du = uprev(2,:);
    uprev = [uan.*(1+y(1,:)); dun.*(1+y(2,:))];
    ua = min(max(ua,0),100);  du = min(max(du,dmin),0);
    % throttle lag (stress case)
    iw = mod(n-1,NL)+1;  Yb(iw,:) = ua;
    ud = Yb(mod(n-1-lagd,NL)+1 + colL);
    ulag = alag.*ulag + (1-alag).*ud;
    uap = ulag;
    wc = min(max(om,20),500);
    mb = 0.5*pm./(k.R*amb.theta_m).*lp(pm).*(g0+g1.*om)*k.Vd.*om/(2*pi)*fr;
    ib = mod(n-1,NB)+1;  Qb(ib,:) = mb./wc;  Zb(ib,:) = du;
    s1 = 2*pi./wc/Ts;  s2 = 2*pi./(5*wc)/Ts;
    i1 = floor(s1); a1 = s1-i1;  i2 = floor(s2); a2 = s2-i2;
    Qd = (1-a1).*Qb(mod(n-1-i1,NB)+1+col) + a1.*Qb(mod(n-2-i1,NB)+1+col);
    zd = (1-a2).*Zb(mod(n-1-i2,NB)+1+col) + a2.*Zb(mod(n-2-i2,NB)+1+col);
    Te = ((e0+e1.*om).*(1-kz.*zd.^2)*k.Hl*4*pi.*Qd/(k.Vd*k.lambda*k.sigma0) - b0*4*pi/k.Vd - (amb.p_e-pm))*k.Vd/(4*pi);
    Tl = PL(n,is)./(wc*k.eta_gen);
    r = pm/amb.p_a;
    psi = (r<0.5)/sqrt(2) + (r>=0.5).*sqrt(max(2*r.*(1-r),0));
    ma = (al0+al1.*uap)*ca.*psi;
    t = (n-1)*Ts;
    if t >= 15
        Jtr = Jtr + Ts*wt.*abs(om-wr);  wmin = min(wmin,om);
        Jact = Jact + abs(ua-ua_old);
        tstall(om<50 & isinf(tstall)) = t;
    end
    ua_old = ua;
    pm = pm + Ts*k.R*amb.theta_m./Vm.*(ma-mb);
    om = om + Ts*(Te-Tl)./Th;
    om = max(om,5);  pm = min(max(pm,3e3),amb.p_a);          % keep stalled runs finite
    ang = ang + om*Ts;  tacc = tacc + Ts;  up = ang >= 2*pi;
    omS(up) = ang(up)./tacc(up);  ang(up) = 0;  tacc(up) = 0;
end
sh = @(v) reshape(v,nC,nS);
R.Jtr = sh(Jtr);  R.Jact = sh(Jact);  R.J = R.Jtr + R.Jact;  R.wmin = sh(wmin);  R.tstall = sh(tstall);
end
