function c = design_lqgi(p, E)
%DESIGN_LQGI  LQGI controller exactly as in the manual (p. 33-36): plant extension (integrator on the throttle input), LQR, observer,
%   series connection (Fig. 2.16), Tustin discretization with Ts = 1 ms. Returns the competition matrices (12 states).
%   p fields: w (design speed rad/s), du (nominal ignition degCA), P (constant-power load added to the design model, W),
%             r1, r2 (penalties on u_alpha and du, normalized), qw (output weight, Q = qw*C'*C), qobs (observer weight), K1 (extension gain)
%   Plant: linplant (analytic linearization of the bench-identified engine, 10 states), design model WITHOUT sensor and extra delays;
%   those are checked afterwards with lin_check and eval_nonlinear.
L0 = linplant(E.ident, E.k, E.amb, p.w, p.du, 0);
Tu = diag([L0.u_alpha, p.du]);   Ty = p.w;
sys = L0.sys;   As = sys.A;   Bs = sys.B*Tu;   Cs = sys.C/Ty;   Ds = zeros(1,2);   % normalized: inputs u/Tu, output y/Ty
As(1,1) = As(1,1) + p.P/(p.w^2*E.k.eta_gen*E.ident.Theta_e);                       % linearized constant-power load
[Tb, Ab] = balance(As);   Bb = Tb\Bs;   Cb = Cs*Tb;                               % rescale the Pade companion states

Ae = 0;   Be = [1 0];   Ce = [p.K1; 0];   De = eye(2);                             % extension, manual eq. (2.6)
n  = size(Ab,1);
A  = [Ab, Bb*Ce; zeros(1,n), Ae];   B = [Bb*De; Be];   C = [Cb, Ds*Ce];            % eq. (2.8), (2.9)
K  = lqr(A, B, p.qw*(C'*C), diag([p.r1 p.r2]));
Lg = lqr(A', C', B*B', p.qobs)';
nx = size(A,1);   Dc = zeros(2,1);
Ac = [Ae, -Be*K; zeros(nx,1), A-B*K-Lg*C];   Bc = [Be*Dc; -Lg];   Cc = [Ce, -De*K];   Dcc = De*Dc;   % Fig. 2.16
sd = c2d(ss(Ac, Bc, Cc, Dcc), E.Ts, 'tustin');
c = struct('ISCS_Ad',sd.A, 'ISCS_Bd',sd.B, 'ISCS_Cd',sd.C, 'ISCS_Dd',sd.D, 'ISCS_Tu',Tu, 'ISCS_Ty',Ty);
c.poles_fb  = eig(A - B*K);   c.poles_obs = eig(A - Lg*C);
end
