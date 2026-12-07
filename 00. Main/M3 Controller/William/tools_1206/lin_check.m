function T = lin_check(c, E, opt)
%LIN_CHECK  Linear stability and margins of a controller on the calibrated bench loop, over model variants, speeds and loads.
%   Loop: linplant (analytic linearization) with Theta_e and k_zeta of each variant, bench speed sensor (mean over one revolution,
%   held), extra ignition delay of nrev crank revolutions (4th-order Pade), bench one-sample delay; controller = DISCRETE matrices.
%   opt.variants: rows [Theta_e  kz_factor  nrev]. Default: Jeremie's calibrated model (0.1848, 1.6, 1) and three neighbours that fit
%   the 30.11 bench about as well (kz 2.0; 2 revolutions; Theta 0.1171 with kz 1, which fits closed loop but not open loop).
%   T: one row per case: theta, kz, nrev, speed, load, stable, mu = min|1+L|, wc = last 0 dB crossing of L, wc_th, wc_ig.
arguments
    c struct
    E struct
    opt.speeds (1,:) double = [80 105 140 200]
    opt.loads  (1,:) double = [0 1200]
    opt.variants (:,3) double = [0.1848 1.6 1; 0.1848 2.0 1; 0.1848 1.6 2; 0.1171 1 1]
end
Ts = E.Ts;   w = logspace(-2, 3, 1200);
Cz = ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Tu*c.ISCS_Cd/c.ISCS_Ty, c.ISCS_Tu*c.ISCS_Dd/c.ISCS_Ty, Ts);
du = c.ISCS_Tu(2,2);
rows = zeros(0, 10);
for v = 1:size(opt.variants,1)
  id = E.ident;  id.Theta_e = opt.variants(v,1);   k = E.k;  k.k_zeta = k.k_zeta*opt.variants(v,2);   nrev = opt.variants(v,3);
  for ws = opt.speeds
    for P = opt.loads
        L0  = linplant(id, k, E.amb, ws, du, P);
        Pc  = L0.sens*L0.sys;
        if nrev > 0, [nn,dd] = pade(nrev*2*pi/ws, 4);  Pc = Pc*blkdiag(1, tf(nn,dd)); end
        Pd = c2d(ss(Pc), Ts, 'zoh');   Pd.InputDelay = [1; 1];   Pd = absorbDelay(Pd);
        Lz = Pd*Cz;
        st = isstable(feedback(Lz, 1));
        G  = squeeze(freqresp(Pd, w));  Cf = squeeze(freqresp(Cz, w));
        Lw = sum(G.*Cf, 1);   Lth = G(1,:).*Cf(1,:);   Lig = G(2,:).*Cf(2,:);
        rows(end+1,:) = [opt.variants(v,:) ws P st min(abs(1+Lw)) lastCross(w,Lw) lastCross(w,Lth) lastCross(w,Lig)]; %#ok<AGROW>
    end
  end
end
T = array2table(rows, 'VariableNames', {'theta','kz','nrev','speed','load','stable','mu','wc','wc_th','wc_ig'});
end

function wc = lastCross(w, L)
i = find(diff(sign(abs(L)-1)) ~= 0);
if isempty(i), wc = 0; else, wc = w(i(end)); end
end
