function [f,R] = score(c,Sc)
% robust score on all model variants x profiles. R.J (nVar x nProf), R.wmin
nv = size(Sc.var,1); np = numel(Sc.prof); R.J = zeros(nv,np); R.wmin = R.J; R.Ja = R.J;
for v = 1:nv
  for p = 1:np
    S = runsim(c,Sc.var(v,:),Sc.G,Sc.prof(p),Sc.noise{p},Sc.ign{p},Sc.tq{p});
    R.J(v,p) = S.J; R.wmin(v,p) = S.wmin; R.Ja(v,p) = S.Ja;
    if v == 1 && S.wmin < 50, f = 1e5 - S.wmin; R.J(:) = NaN; return, end
  end
end
w = Sc.wv(:)/sum(Sc.wv);
f = sum(w.*mean(R.J,2)) + sum(max(0,60-R.wmin(:)))*8 + 500*sum(R.wmin(:)<50);
end
