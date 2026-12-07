function nm = name_controller(file, num)
%NAME_CONTROLLER  File name in William's convention, c<num>_du<..>_w<..>_th<..>_ig<..>_wc<..>_KI<..>.mat:
%   du, w      nominal ignition retard [degCA] and nominal speed [rad/s] (ISCS_Tu, ISCS_Ty)
%   th, ig     controller alone, normalized: highest frequency with gain 1 per output (exactly as _Testing/rename_controllers)
%   KI         integral gain of the throttle (as rename_controllers)
%   wc         loop crossover from OUR model (Theta 0.1848, check_controller), the largest over the 6 operating points
% Nothing is renamed or moved: copy the file yourself under the returned name.
c  = load(file);   Ts = 1e-3;
w  = logspace(-2, log10(0.999*pi/Ts), 20000);
N  = squeeze(freqresp(ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, Ts), w));
th = hx(N(1,:), w);   ig = hx(N(2,:), w);
g0 = squeeze(freqresp(ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, Ts), 1e-3));
KI = abs(g0(1))*1e-3*abs(c.ISCS_Tu(1,1))/c.ISCS_Ty;
T  = check_controller(string(file), plot=false, quiet=true);   wc = max(T.w_c(T.load_W >= 0));
nm = sprintf('c%d_du%d_w%d_th%s_ig%s_wc%s_KI%s.mat', num, round(abs(c.ISCS_Tu(2,2))), round(c.ISCS_Ty), ...
             t2(th,0), t2(ig,0), t2(wc,1), t2(KI,4));
fprintf('%s  ->  %s\n', file, nm);
end
function wx = hx(g, w)
i = find(abs(g) >= 1, 1, 'last');   if isempty(i), wx = NaN; else, wx = w(i); end
end
function s = t2(x, nd)
if isnan(x), s = 'NA'; else, s = strrep(sprintf('%.*f', nd, x), '.', 'p'); end
end
