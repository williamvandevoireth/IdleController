function A = fill_scores(E, file)
%FILL_SCORES  Nonlinear score (eval_nonlinear, runs 12 + 13, seed 1) for every compliant archive entry that has none yet.
%   Same score as rules_search: J13 + 5*J12 + 3000*stall + 40*max(0, 80 - minimum speed after 3 s).
A = load(file).A;   k = find([A.viol] == 0 & ~isfinite([A.score]));
for i = k
    S = eval_nonlinear(A(i).c, E, runs=[12 13], seed=1);
    A(i).J12 = S.J(1);  A(i).J13 = S.J(2);  A(i).Jt13 = S.J_track(2);  A(i).Ja13 = S.J_act(2);  A(i).stall = any(S.stall(:));
    wm = inf;  nc = 0;  nt = 0;
    for rr = S.R(:)', kk = rr.t_sim > 3;  wm = min(wm, min(rr.w_sim(kk)));  nc = nc + sum(rr.du_sim(kk) >= -1e-6);  nt = nt + sum(kk); end
    A(i).wmin = wm;   A(i).clip0 = nc/max(nt,1);
    A(i).score = A(i).J13 + 5*A(i).J12 + 3000*A(i).stall + 40*max(0, 80 - wm);
end
save(file, 'A');
fprintf('fill_scores: %d scored\n', numel(k));
end
