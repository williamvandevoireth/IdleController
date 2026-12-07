function T = lin_check(c, E, opt)
%LIN_CHECK  Linear stability and margins of a controller on the calibrated bench loop, over speeds and loads.
%   Loop: bench-identified plant (linplant, kz dynamic scale opt.kz), bench speed sensor (mean over one revolution, held), extra ignition
%   delay of opt.nrev crank revolutions (4th-order Pade), bench one-sample delay; controller = DISCRETE matrices (what runs on the ECU).
%   T: one row per case: speed, load, kz, stable, mu = min|1+L|, wc = last 0 dB crossing of L, wc_th, wc_ig = crossings of each path.
arguments
    c struct
    E struct
    opt.speeds (1,:) double = [70 100 140 200]
    opt.loads  (1,:) double = [0 1200]
    opt.kz     (1,:) double = 1
    opt.nrev   (1,1) double = 1
end
Ts = E.Ts;   w = logspace(-2, 3, 1500);
Cz = ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Tu*c.ISCS_Cd/c.ISCS_Ty, c.ISCS_Tu*c.ISCS_Dd/c.ISCS_Ty, Ts);
du = c.ISCS_Tu(2,2);
rows = [];
for kz = opt.kz
  for ws = opt.speeds
    for P = opt.loads
        L0  = linplant(E.ident, E.k, E.amb, ws, du, P);
        sys = L0.sys;   sys.B(:,2) = sys.B(:,2)*kz;
        Pc  = L0.sens*sys;
        if opt.nrev > 0, [nn,dd] = pade(opt.nrev*2*pi/ws, 4);  Pc = Pc*blkdiag(1, tf(nn,dd)); end
        Pd = c2d(Pc, Ts, 'zoh');   Pd.InputDelay = [1; 1];   Pd = absorbDelay(Pd);
        Lz = Pd*Cz;
        st = isstable(feedback(Lz, 1));
        Lw = squeeze(freqresp(Lz, w)).';
        G  = squeeze(freqresp(Pd, w));           % 2 x Nw
        Cf = squeeze(freqresp(Cz, w));           % 2 x Nw
        Lth = G(1,:).*Cf(1,:);   Lig = G(2,:).*Cf(2,:);
        lc = @(x) lastCross(w, x);
        rows = [rows; ws P kz st min(abs(1+Lw)) lc(Lw) lc(Lth) lc(Lig)]; %#ok<AGROW>
    end
  end
end
T = array2table(rows, 'VariableNames', {'speed','load','kz','stable','mu','wc','wc_th','wc_ig'});
end

function wc = lastCross(w, L)
i = find(diff(sign(abs(L)-1)) ~= 0);
if isempty(i), wc = 0; else, wc = w(i(end)); end
end
