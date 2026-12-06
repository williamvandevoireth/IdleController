function [c, info] = design_v2(p)
%DESIGN_V2  LQGI controller on the bench-calibrated plant, with time-scale separation imposed by the structure (step 4).
%
%   c = design_v2(struct('r1',3e-3,'qw',10))      fields not given take the defaults below
%   Returns c with the six competition matrices (ISCS_Ad, ISCS_Bd, ISCS_Cd, ISCS_Dd, ISCS_Tu, ISCS_Ty).
%
%   Plant: Engine_Plant_Norm linearized at (w, du) with the calibration of step 2 (k_zeta x kz, Vm x vm), plus the linearized
%   constant-power load P [W], plus the delays of the bench (3rd-order Pade each): speed sensor ~ one revolution + tdel on the
%   output, nrev_ign revolutions on the ignition input; the whole is reduced to nord = 10 states by balanced truncation, so
%   the controller has 12 states as required.
%   Structure (rate = true, default): the throttle acts ONLY through the integrator of the plant extension (De = diag(0,1)):
%   the LQR input on the throttle side is the throttle RATE, penalised by r1, so the throttle channel rolls off by itself
%   (slow throttle) while the ignition acts directly (fast ignition) - the separation of time scales asked for by the
%   assistants (Exercise Class 11, slides 3-6). rate = false gives the manual's standard extension (De = I) for comparison.
def = struct('w',105, 'du',-20, 'P',2000, 'r1',3e-3, 'r2',1, 'qw',10, 'qobs',1e-3, 'K1',1, 'rate',true, ...
             'nord',10, 'tdel',0, 'nrev_ign',1, 'kz',1.6, 'kzs',1, 'vm',0.7723, 'Ts',1e-3);   % kz: dynamic ignition gain, kzs: operating point
if nargin < 1, p = struct(); end
f = fieldnames(def);   for i = 1:numel(f), if ~isfield(p, f{i}), p.(f{i}) = def.(f{i}); end, end

Lm  = lin_cal(p.w, p.du, p.kzs, p.vm, p.kz);
S   = load(fullfile(fileparts(mfilename('fullpath')), 'LinModels_bench_jeremie.mat'));   Theta = S.ident.Theta_e;   eta_gen = 0.7;
A   = Lm.A;   iw = find(abs(Lm.C) > 0.5, 1);
A(iw,iw) = A(iw,iw) + p.P/(Lm.omega_e_nom^2*eta_gen*Theta);             % linearized constant-power load (robustness)
[Tb, Ab] = balance(A);   Bb = Tb\Lm.B;   Cb = Lm.C*Tb;
sysP = ss(Ab, Bb, Cb, Lm.D);
tau  = 2*pi/Lm.omega_e_nom + p.tdel;   [nd, dd] = pade(tau, 3);          % speed sensor (+ extra) on the output
tig  = p.nrev_ign*2*pi/Lm.omega_e_nom; [nz, dz] = pade(max(tig,1e-6), 3); % ignition delay on input 2
sysD = ss(tf(nd, dd)) * sysP * blkdiag(ss(1), ss(tf(nz, dz)));
sysD = balred(sysD, p.nord, balredOptions('StateElimMethod', 'Truncate'));
[A0, B0, C0, D0] = ssdata(sysD);   [T2, A0] = balance(A0);   B0 = T2\B0;   C0 = C0*T2;
n = size(A0, 1);
if n + 2 ~= 12, error('design_v2: plant has %d states, the controller would have %d instead of 12 (set nred).', n, n+2); end

Ae = 0;   Be = [1 0];   Ce = [p.K1; 0];
if p.rate, De = diag([0 1]); else, De = eye(2); end
Ax = [A0, B0*Ce; zeros(1,n), Ae];   Bx = [B0*De; Be];   Cx = [C0, D0*Ce];
K  = lqr(Ax, Bx, p.qw*(Cx'*Cx), diag([p.r1 p.r2]));
Lg = lqr(Ax', Cx', Bx*Bx', p.qobs)';
nx = size(Ax,1);
Ac = [Ae, -Be*K; zeros(nx,1), Ax - Bx*K - Lg*Cx];
Bc = [0; -Lg];
Cc = [Ce, -De*K];
Dc = zeros(2,1);
sd = c2d(ss(Ac, Bc, Cc, Dc), p.Ts, 'tustin');
c = struct('ISCS_Ad',sd.A, 'ISCS_Bd',sd.B, 'ISCS_Cd',sd.C, 'ISCS_Dd',sd.D, ...
           'ISCS_Tu',diag([Lm.u_alpha_nom, p.du]), 'ISCS_Ty',Lm.omega_e_nom);
info = struct('p',p, 'K',K, 'L',Lg, 'poles_K',eig(Ax - Bx*K), 'poles_L',eig(Ax - Lg*Cx), 'Lm',Lm);
end
