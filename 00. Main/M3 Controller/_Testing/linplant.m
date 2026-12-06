function L = linplant(id, k, amb, w, du, Pload)
% Equilibrium and linearization of the engine at speed w [rad/s], ignition du [degCA], constant-power load Pload [W].
% L.sys: physical units, inputs [u_alpha %, du degCA], output omega [rad/s]; 4th order Pade delays (10 states). Design model.
% L.sens: bench speed sensor (mean over one revolution, held until the next): ((1-e^(-sT))/(sT))^2, T = 2*pi/w, Pade 4 (8 states).
% L.sysSens = L.sens*L.sys: plant as the controller sees it (18 states). Use it for analysis, not for the 12-state design.
fr = 1/(1+1/(k.lambda*k.sigma0));
lp = @(pm) (k.Vc+k.Vd)/k.Vd - k.Vc/k.Vd*(amb.p_e./pm).^(1/k.kappa);
mbf = @(pm,w) 0.5*pm./(k.R*amb.theta_m).*lp(pm).*(id.gamma0+id.gamma1*w)*k.Vd.*w/(2*pi)*fr;
Tef = @(w,pm,Q,du) ((id.eta0+id.eta1*w).*(1-k.k_zeta*du.^2)*k.Hl*4*pi*Q/(k.Vd*k.lambda*k.sigma0) - id.beta0*4*pi/k.Vd - (amb.p_e-pm))*k.Vd/(4*pi);
net = @(pm) Tef(w,pm,mbf(pm,w)/w,du) - Pload/(w*k.eta_gen);
pm = fzero(net, [5e3 99e3]);
thr = @(u,pm) (id.alpha0+id.alpha1*u)*amb.p_a/sqrt(k.R*amb.theta_a).*((pm/amb.p_a<0.5)/sqrt(2) + (pm/amb.p_a>=0.5).*sqrt(max(2*pm/amb.p_a.*(1-pm/amb.p_a),0)));
mb = mbf(pm,w);  Q = mb/w;
ua = (mb/(thr(1,pm)-thr(0,pm))*1) - id.alpha0/id.alpha1;                 % ma is affine in u_alpha
d = @(f,x) (f(x*(1+1e-6)+1e-9) - f(x*(1-1e-6)-1e-9))/(2*(x*1e-6)+sign(x+eps)*2e-9);
g = k.R*amb.theta_m/id.Vm;
a_pp = g*(d(@(p) thr(ua,p),pm) - d(@(p) mbf(p,w),pm));
a_pw = -g*d(@(x) mbf(pm,x),w);
b_pu = g*(thr(ua+1,pm)-thr(ua,pm));
dQ_dp = d(@(p) mbf(p,w)/w, pm);   dQ_dw = d(@(x) mbf(pm,x)/x, w);
t_w = d(@(x) Tef(x,pm,Q,du), w) + Pload/(w^2*k.eta_gen);
t_p = d(@(p) Tef(w,p,Q,du), pm);
t_Q = d(@(q) Tef(w,pm,q,du), Q);
t_d = d(@(x) Tef(w,pm,Q,x), du);
[n1,m1] = pade(2*pi/w,4);   [A1,B1,C1,D1] = ssdata(ss(tf(n1,m1)));
[n2,m2] = pade(2*pi/(5*w),4); [A2,B2,C2,D2] = ssdata(ss(tf(n2,m2)));
J = id.Theta_e;
% states [w; pm; x1(4); x2(4)]
A = [ (t_w + t_Q*D1*dQ_dw)/J, (t_p + t_Q*D1*dQ_dp)/J, t_Q*C1/J, t_d*C2/J;
      a_pw, a_pp, zeros(1,8);
      B1*dQ_dw, B1*dQ_dp, A1, zeros(4);
      zeros(4,1), zeros(4,1), zeros(4), A2 ];
B = [0, t_d*D2/J; b_pu, 0; zeros(4,2); zeros(4,1), B2];
C = [1 zeros(1,9)];
L.sys = ss(A,B,C,[0 0]);
T = 2*pi/w;   [n3,d3] = pade(T,4);   p3 = d3 - n3;            % 1 - e^(-sT) has a zero at s = 0: divide by s exactly
avg = tf(p3(1:end-1)/T, d3);   L.sens = ss(avg*avg);   L.sysSens = L.sens*L.sys;
L.w = w;  L.du = du;  L.P = Pload;  L.pm = pm;  L.u_alpha = ua;  L.Q = Q;
end
