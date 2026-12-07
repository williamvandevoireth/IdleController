function [f,T] = fitcost(par,G,D,idx)
f = 0; T = zeros(numel(idx),6); z = zeros(numel(D(1).ref),1);
for n = 1:numel(idx)
  d = D(idx(n)); [S,w,u,du] = runsim(d.c,par,G,d,z,z);
  ew = rms(w-d.w); eu = rms(u-d.u); ed = rms(du-d.du);
  f = f + ew/3 + eu/0.25 + ed/5 + 3*abs(log(S.J/d.J));
  T(n,:) = [ew eu ed S.J d.J S.wmin];
end
f = f/numel(idx);
end
