function r = ctrl_rules(c, E, npts)
%CTRL_RULES  Linear checks of the course requirements for one controller (manual p. 32-36, 39; Exercise Class 8, 10, 11 slides).
%   Model: Jeremie's calibrated model (Theta 0.1848, k_zeta x1.6, +1 ignition revolution, bench sensor, 1-sample delay) = "nominal";
%   variants kz x2.0 and +2 revolutions must also be stable.
%   HARD (r.viol = 0 only if all hold):
%     - stable at 70, 85, 105, 140, 200 rad/s and the design speed, load 0 and 1150 W, nominal + 2 variants   (manual p. 32, 39)
%     - mu = min|1+L| >= 0.5 and wc <= 4 rad/s at the DESIGN POINT (speed ISCS_Ty, loads E.mu_loads, default 0)
%       (manual p. 33; Class 10 slide 10: "L(s) with wc <= 4"; Class 8: linearize at a single operating point)
%     - integral action (KI > 0), matrix sizes 12x12, 12x1, 2x12, 2x1                                            (p. 32, 39)
%   SOFT (r.soft >= 0, added to the search score; guidelines given with "approximately"):
%     - time-scale separation: e->u_th ~ 1..10 rad/s, e->du_ign ~ 100..1000 rad/s   (Class 11 slide 6), log-distance outside
%     - observer ~3x faster than the controller (Class 10 slide 6, manual p. 36): log-distance of the pole ratio outside 2..4
%   Not linear (checked in simulation): speed >= 50 rad/s (target 60), recovery 0.5-1 s, ignition may saturate at 0 (Class 10 slide 10).
%   r.mu_all / r.wc_all = worst over all speeds and loads (reported, not required).
if nargin < 3, npts = 3000; end
r = struct('ok',false, 'viol',Inf, 'soft',Inf, 'n_unst',NaN, 'mu',NaN, 'wc',NaN, 'wc105',NaN, 'ratio',NaN, 'th',NaN, 'ig',NaN, 'KI',NaN, ...
           'sizes',false, 'T',[], 'mu_all',NaN, 'wc_all',NaN, 'v',[]);
n = ctrl_numbers(c, npts);   r.th = n.th;   r.ig = n.ig;   r.KI = n.KI;
r.sizes = isequal(size(c.ISCS_Ad),[12 12]) && isequal(size(c.ISCS_Bd),[12 1]) && isequal(size(c.ISCS_Cd),[2 12]) && isequal(size(c.ISCS_Dd),[2 1]);
if isfield(c,'poles_fb') && ~isempty(c.poles_fb), r.ratio = max(real(c.poles_obs))/max(real(c.poles_fb)); end
wd = round(c.ISCS_Ty);
nN = E.mdl.nrev;                                   % nominal ignition-delay hypothesis of the model the controller is designed on (1 or 2 revolutions)
T = lin_check(c, E, speeds=unique([70 85 105 140 200 wd]), loads=[0 1150], variants=[0.1848 1.6 nN; 0.1848 2.0 nN; 0.1848 1.6 3-nN]);
nom = T.kz == 1.6 & T.nrev == nN;
mL = 0;  if isfield(E, 'mu_loads'), mL = E.mu_loads; end
dp = nom & T.speed == wd & ismember(T.load, mL);
r.T = T;   r.n_unst = sum(~T.stable);   r.mu = min(T.mu(dp));   r.wc = max(T.wc(dp));
r.mu_all = min(T.mu(nom));   r.wc_all = max(T.wc(nom));
r.wc105 = T.wc(nom & T.speed == 105 & T.load == 0);
lg = @(x) log10(max(x, 1e-6));
v = [ 3*r.n_unst/height(T)*10
      max(0, 0.5 - r.mu)*10
      max(0, r.wc - 4)
      10*(~(r.KI > 0)) + 10*(~r.sizes) ];
v(isnan(v)) = 5;   r.v = v';   r.viol = sum(v);
% smooth form of the crossover ranges: |C_th| >= 1 at 1 rad/s and <= 1 at 10 rad/s; |C_ig| >= 1 at 100 and <= 1 at 1000 rad/s
Cz = ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, 1e-3);   G = abs(squeeze(freqresp(Cz, [1 10 100 1000])));   % 2 x 4, normalized
r.Cgain = G;
s = [ max(0, -log10(G(1,1))) + max(0, log10(G(1,2)))
      max(0, -log10(G(2,3))) + max(0, log10(G(2,4)))
      max(0, lg(2) - lg(r.ratio)) + max(0, lg(r.ratio) - lg(4)) ];
s(isnan(s)) = 1;   r.s = s';   r.soft = sum(s);
r.ok = r.viol == 0;
end
