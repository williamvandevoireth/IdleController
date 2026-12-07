function n = ctrl_numbers(c, npts)
%CTRL_NUMBERS  The key numbers of a controller exactly as _Testing/rename_controllers.m defines them (used in our file names):
%   th, ig = throttle / ignition frequency [rad/s]: controller ALONE (normalized matrices), highest frequency with |gain| >= 1
%   KI     = integral gain of the throttle (physical units, %/(rad/s)/s), KIig likewise for the ignition
%   du = |nominal ignition| [degCA], w = nominal speed [rad/s].  npts: frequency points (rename_controllers uses 20000).
if nargin < 2, npts = 20000; end
Ts = 1e-3;   w = logspace(-2, log10(0.999*pi/Ts), npts);
Cz = ss(c.ISCS_Ad, c.ISCS_Bd, c.ISCS_Cd, c.ISCS_Dd, Ts);
N  = squeeze(freqresp(Cz, w));
n.th = hi0(N(1,:), w);   n.ig = hi0(N(2,:), w);
g0 = squeeze(freqresp(Cz, 1e-3));
n.KI   = abs(g0(1))*1e-3*abs(c.ISCS_Tu(1,1))/c.ISCS_Ty;
n.KIig = abs(g0(2))*1e-3*abs(c.ISCS_Tu(2,2))/c.ISCS_Ty;
n.du = abs(c.ISCS_Tu(2,2));   n.w = c.ISCS_Ty;
end
function wx = hi0(g, w)
i = find(abs(g) >= 1, 1, 'last');
if isempty(i), wx = NaN; else, wx = w(i); end
end
