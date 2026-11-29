function [c, info] = lqgi_design(env, p)
% LQGI of manual p.33-36. p: w, du, P (design load, linearized pole only, as in the team scripts), r1, r2, qw, qobs
L0 = linplant(env.ident, env.k, env.amb, p.w, p.du, 0);
Tu = diag([L0.u_alpha, p.du]);  Ty = p.w;
sn = (1/Ty)*L0.sys*Tu;                       % normalized plant
As = sn.A;  Bs = sn.B;  Cs = sn.C;
As(1,1) = As(1,1) + p.P/(p.w^2*env.k.eta_gen*env.ident.Theta_e);
[Tb,Ab] = balance(As);  Bb = Tb\Bs;  Cb = Cs*Tb;
A = [Ab, Bb*[1;0]; zeros(1,11)];  B = [Bb; 1 0];  C = [Cb 0];
K = lqr(A, B, p.qw*(C'*C), diag([p.r1 p.r2]));
Lg = lqr(A', C', B*B', p.qobs)';
Ac = [0, -[1 0]*K; zeros(11,1), A-B*K-Lg*C];  Bc = [0; -Lg];  Cc = [[1;0], -K];  Dc = zeros(2,1);
sd = c2d(ss(Ac,Bc,Cc,Dc), 1e-3, 'tustin');
c = struct('ISCS_Ad',sd.A,'ISCS_Bd',sd.B,'ISCS_Cd',sd.C,'ISCS_Dd',sd.D,'ISCS_Tu',Tu,'ISCS_Ty',Ty);
info.L0 = L0;
end
