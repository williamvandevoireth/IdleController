function [w,um,ud] = simcl(Ad,Bd,Cd,Dd,Tu,Ty,par,k,id,ref,Pl,amb,noise,ignnoise,tqn)
%SIMCL  Closed-loop nonlinear engine + ECU, 1 ms. par = [beta0 etaScale loadFactor kzScale Theta Vm nrevIgn fricSlope]
%  ref [rad/s], Pl [W, 0 when off], amb = [theta_a p_a theta_m p_e], noise = speed noise, ignnoise = combustion scatter [degCA]
dt = 1e-3; N = numel(ref); Npre = 8000; NB = 1024;
beta0 = par(1); es = par(2); lf = par(3); kz = k(10)*par(4); Th = par(5); Vm = par(6); nrev = par(7); fs = par(8);
R=k(1); Vd=k(2); Vc=k(3); s0=k(4); kap=k(5); Hl=k(7); etag=k(9);
a0=id(1); a1=id(2); g0=id(3); g1=id(4); e0=id(5); e1=id(6);
w = zeros(N,1); um = zeros(N,1); ud = zeros(N,1);
thA=amb(1); pa=amb(2); thM=amb(3); pe=amb(4); fr = 1/(1+1/s0);
wr = ref(1); du = Tu(2,2); v = wr;
% start near equilibrium of the nominal point
pm = 3e4; x = zeros(12,1); uo = [Tu(1,1); Tu(2,2)];
lp = (Vc+Vd)/Vd - Vc/Vd*(pe/pm)^(1/kap);
Qb = zeros(NB,1) + 0.5*pm/(R*thM)*lp*(g0+g1*v)*Vd/(2*pi)*fr; Db = zeros(NB,1) + du;
ang = 0; ta = 0; whold = v; wm = v; ib = 0;
for j = 1-Npre : N
    i = max(j,1);
    ang = ang + v*dt; ta = ta + dt;
    if ang >= 2*pi, whold = ang/ta; ang = 0; ta = 0; end
    e = (ref(i) - wm)/Ty;
    wm = whold + noise(i);
    y = Cd*x + Dd*e; x = Ad*x + Bd*e;
    ucmd = [Tu(1,1)*(y(1)+1); Tu(2,2)*(y(2)+1)];
    ua = min(7.5, max(0, uo(1))); du = min(0, max(-50, uo(2)));
    uo = ucmd;
    r = pm/pa;
    if r < 0.5, psi = 1/sqrt(2); else, psi = sqrt(max(2*r*(1-r),0)); end
    ma = (a0+a1*ua)*pa/sqrt(R*thA)*psi;
    lp = (Vc+Vd)/Vd - Vc/Vd*(pe/pm)^(1/kap);
    mb = 0.5*pm/(R*thM)*lp*(g0+g1*v)*Vd*v/(2*pi)*fr;
    ib = ib + 1; if ib > NB, ib = 1; end
    Qb(ib) = mb/v; Db(ib) = du;
    nq = min(NB-1, round(2*pi/v/dt)); nd = min(NB-1, round((2*pi/(5*v) + nrev*2*pi/v)/dt));
    iq = ib - nq; if iq < 1, iq = iq + NB; end
    id2 = ib - nd; if id2 < 1, id2 = id2 + NB; end
    dud = min(0, Db(id2) + ignnoise(i));
    ez = 1 - kz*dud^2;
    Te = es*(e0+e1*v)*ez*Hl*Qb(iq)/s0 - (beta0 + fs*(v-120)) - (pe-pm)*Vd/(4*pi);
    Tl = lf*Pl(i)/(v*etag); if j < 1, Tl = 0; end
    Tl = Tl + tqn(i);
    v = v + dt*(Te - Tl)/Th; v = min(500, max(20, v));
    pm = pm + dt*R*thM/Vm*(ma - mb); pm = min(pa, max(5e3, pm));
    if j >= 1, w(j) = v; um(j) = ucmd(1); ud(j) = du; end
end
um = min(7.5, max(0, um));
end
