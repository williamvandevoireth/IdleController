function [Wm, J] = evalset(C, S, grp, E, batch)
% min speed per controller and case group; mean J over given scenarios
nC = numel(C);  nS = numel(S);  W = zeros(nC,nS);  J = zeros(nC,nS);
perC = max(1, floor(batch/nS));
for a = 1:perC:nC
    ii = a:min(a+perC-1,nC);
    Si = S;
    % reference before the first step = nominal speed of each controller
    for i = ii
        Sx = S;  for j = 1:nS, Sx(j).wref(isnan(Sx(j).wref)) = C(i).ISCS_Ty; end
        if perC == 1, Si = Sx; end
    end
    if perC > 1, for j = 1:nS, Si(j).wref(isnan(Si(j).wref)) = 100; end, end
    R = fastbench(C(ii), Si, E);  W(ii,:) = R.wmin;  J(ii,:) = R.J;
end
G = max(grp);  Wm = zeros(nC,G);
for g = 1:G, Wm(:,g) = min(W(:,grp==g),[],2); end
end
