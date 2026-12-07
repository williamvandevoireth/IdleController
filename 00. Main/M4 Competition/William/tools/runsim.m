function [S,w,u,du] = runsim(c,par,G,prof,noise,ign,tqn)
if nargin < 7, tqn = zeros(size(noise)); end
% one closed-loop run; S.J as competition cost (manual p. 39)
[w,u,du] = simcl(c.ISCS_Ad,c.ISCS_Bd,c.ISCS_Cd,c.ISCS_Dd,c.ISCS_Tu,c.ISCS_Ty,par,G.kv,G.idv,prof.ref,prof.Pl,prof.amb,noise,ign,tqn);
km = (1/(1-G.kv(10)*c.ISCS_Tu(2,2)^2))^2.5;
S.Jt = sum(0.2*km*abs(w-prof.ref))*1e-3; S.Ja = sum(abs(diff(u))); S.J = S.Jt+S.Ja;
S.wmin = min(w); S.stall = S.wmin < 50;
end
